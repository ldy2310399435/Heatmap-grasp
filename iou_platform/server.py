"""Local LabelMe / YOLO segmentation evaluator. No ROS or robot interfaces."""
import argparse
import base64
import binascii
import csv
from collections import defaultdict
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
LOCK = threading.RLock()
MODEL_LOCK = threading.Lock()
SAMPLES = []
REFERENCE_TEMPLATES = defaultdict(list)
TEMPLATE_SIZE = 192
TEMPLATE_SPAN = 176
RESULTS = {}
JOB = {'running': False, 'done': 0, 'total': 0, 'error': None, 'current': ''}
MODEL = None
ARGS = None
MODEL_SHA = ''
CONF = 0.25


def mask(points, height, width):
    canvas = np.zeros((height, width), np.uint8)
    if len(points) >= 3:
        cv2.fillPoly(canvas, [np.rint(points).astype(np.int32)], 1)
    return canvas.astype(bool)


def iou(a, b):
    union = np.count_nonzero(a | b)
    return float(np.count_nonzero(a & b) / union) if union else 0.0


def outline_geometry(polygons):
    points = np.concatenate(polygons)
    minimum, maximum = points.min(axis=0), points.max(axis=0)
    return (minimum + maximum) / 2, float((maximum - minimum).max())


def normalized_mask(polygons, center, span):
    return np.logical_or.reduce([
        mask((polygon - center) * (TEMPLATE_SPAN / span) + TEMPLATE_SIZE / 2,
             TEMPLATE_SIZE, TEMPLATE_SIZE)
        for polygon in polygons
    ])


def index_templates():
    REFERENCE_TEMPLATES.clear()
    for sample in SAMPLES:
        for instance in sample['gt']:
            polygons = [np.asarray(polygon, dtype=float) for polygon in instance['polygons']
                        if len(polygon) >= 3]
            if not polygons:
                continue
            center, span = outline_geometry(polygons)
            if span <= 0:
                continue
            REFERENCE_TEMPLATES[instance['label']].append({
                'sample_id': sample['id'], 'name': sample['name'],
                'mask': normalized_mask(polygons, center, span),
                'outlines': [(polygon - center) / span for polygon in polygons],
            })


def match_live_templates(predictions):
    rows, references = [], []
    for index, prediction in enumerate(predictions):
        label = prediction['label']
        row = {'label': label, 'prediction_index': index, 'confidence': prediction['confidence'],
               'iou': None, 'source': None}
        rows.append(row)
        templates = REFERENCE_TEMPLATES.get(label)
        points = np.asarray(prediction['points'], dtype=float)
        if not templates or len(points) < 3:
            continue
        center, span = outline_geometry([points])
        if span <= 0:
            continue
        predicted_mask = normalized_mask([points], center, span)
        score, template = max(
            ((iou(predicted_mask, candidate['mask']), candidate) for candidate in templates),
            key=lambda match: match[0],
        )
        row.update(iou=score, source=template['name'], source_id=template['sample_id'])
        references.append({'label': label, 'prediction_index': index,
                           'polygons': [(outline * span + center).tolist()
                                        for outline in template['outlines']]})
    return rows, references


def score_instances(gt, predicted, height, width, threshold=0.75):
    """Class-aware one-to-one greedy matching; unmatched GT contributes zero."""
    gm = [np.logical_or.reduce([mask(p, height, width) for p in g['polygons']]) for g in gt]
    pm = [mask(p['points'], height, width) for p in predicted]
    pairs = sorted([(iou(gm[i], pm[j]), i, j) for i, g in enumerate(gt)
                    for j, p in enumerate(predicted) if g['label'] == p['label']], reverse=True)
    matched_gt, matched_pred, matches = set(), set(), {}
    for overlap, i, j in pairs:
        if overlap > 0 and i not in matched_gt and j not in matched_pred:
            matches[i] = (j, overlap)
            matched_gt.add(i)
            matched_pred.add(j)
    rows = []
    for i, g in enumerate(gt):
        j, overlap = matches.get(i, (None, 0.0))
        # BBox IoU is reported separately; mask IoU determines this platform's pass.
        bbox_iou = 0.0
        if j is not None:
            ga = np.concatenate([np.asarray(p) for p in g['polygons']])
            pa = np.asarray(predicted[j]['points'])
            gmin, gmax, pmin, pmax = ga.min(0), ga.max(0), pa.min(0), pa.max(0)
            inter = np.maximum(0, np.minimum(gmax, pmax) - np.maximum(gmin, pmin)).prod()
            area = (gmax-gmin).prod() + (pmax-pmin).prod() - inter
            bbox_iou = float(inter / area) if area > 0 else 0.0
        rows.append({'label': g['label'], 'prediction_index': j, 'iou': overlap,
                     'bbox_iou': bbox_iou, 'passed': overlap >= threshold,
                     'confidence': predicted[j]['confidence'] if j is not None else None,
                     'status': '达标' if overlap >= threshold else ('低于阈值' if j is not None else '漏检或类别错误')})
    return rows, [j for j in range(len(predicted)) if j not in matched_pred]


def load_samples():
    images = {p.stem: p for p in (ARGS.data / 'images').iterdir() if p.is_file()}
    skipped = defaultdict(int)
    for label_path in sorted((ARGS.data / 'labels').glob('*.json')):
        data = json.loads(label_path.read_text(encoding='utf-8-sig'))
        if label_path.stem not in images:
            raise ValueError(f'No corresponding image: {label_path.name}')
        groups = {}
        for index, shape in enumerate(data['shapes']):
            if shape['shape_type'] != 'polygon':
                skipped[shape['shape_type']] += 1
                continue
            key = (shape['label'], shape.get('group_id') if shape.get('group_id') is not None else f'polygon-{index}')
            groups.setdefault(key, {'label': shape['label'], 'polygons': []})['polygons'].append(shape['points'])
        if data['shapes'] and not groups:
            continue
        path = images[label_path.stem]
        fingerprint = hashlib.sha256(label_path.read_bytes() + f'{path.stat().st_size}:{path.stat().st_mtime_ns}'.encode()).hexdigest()
        SAMPLES.append({'id': str(len(SAMPLES)), 'name': path.name, 'path': path,
                        'width': data['imageWidth'], 'height': data['imageHeight'],
                        'gt': list(groups.values()), 'fingerprint': fingerprint})
    if skipped:
        print(f'Skipped non-polygon annotations: {dict(skipped)}', flush=True)


def cache_file(sample, confidence):
    key = hashlib.sha256(f'{MODEL_SHA}:{sample["fingerprint"]}:{confidence}:640:mask-v1'.encode()).hexdigest()
    return ROOT / 'results' / f'{key}.json'


def predict(image, confidence):
    global MODEL
    import torch
    from ultralytics import YOLO
    if MODEL is None:
        torch.set_num_threads(2)
        MODEL = YOLO(str(ARGS.model), task='segment')
    result = MODEL.predict(image, conf=confidence, iou=0.7, imgsz=640,
                           device=0 if torch.cuda.is_available() else 'cpu', verbose=False)[0]
    predicted = []
    if result.masks is not None:
        for polygon, box in zip(result.masks.xy, result.boxes):
            predicted.append({'label': result.names[int(box.cls.item())],
                              'confidence': float(box.conf.item()), 'points': polygon.tolist()})
    return predicted


def evaluate(sample, confidence):
    image = cv2.imdecode(np.fromfile(str(sample['path']), np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (sample['height'], sample['width']):
        raise ValueError('Image dimensions differ from ground-truth metadata')
    start = time.perf_counter()
    with MODEL_LOCK:
        predicted = predict(image, confidence)
    rows, unmatched = score_instances(sample['gt'], predicted, sample['height'], sample['width'])
    return {'id': sample['id'], 'name': sample['name'], 'predictions': predicted,
            'rows': rows, 'unmatched_predictions': unmatched,
            'milliseconds': round((time.perf_counter()-start)*1000, 1),
            'confidence_threshold': confidence, 'iou_threshold': 0.75,
            'metric': 'class-aware instance mask IoU', 'model_sha256': MODEL_SHA}


def live_reference(value, height, width):
    if not isinstance(value, list) or len(value) > 20:
        raise ValueError('参考轮廓最多包含 20 个实例')
    reference = []
    for instance in value:
        if not isinstance(instance, dict) or not isinstance(instance.get('label'), str):
            raise ValueError('参考轮廓缺少类别')
        label = instance['label']
        polygons = instance.get('polygons')
        if not label or len(label) > 120 or not isinstance(polygons, list) or not 1 <= len(polygons) <= 20:
            raise ValueError('参考轮廓格式无效')
        for polygon in polygons:
            if not isinstance(polygon, list) or not 3 <= len(polygon) <= 4000:
                raise ValueError('每个参考轮廓需要至少 3 个点')
            for point in polygon:
                if not isinstance(point, list) or len(point) != 2 or not all(type(n) in (float, int) for n in point):
                    raise ValueError('参考轮廓坐标无效')
                if not (0 <= point[0] <= width and 0 <= point[1] <= height):
                    raise ValueError('参考轮廓超出画面')
        reference.append({'label': label, 'polygons': polygons})
    return reference


def worker(ids, confidence):
    try:
        for sid in ids:
            sample = SAMPLES[int(sid)]
            with LOCK:
                JOB['current'] = sample['name']
            cached = cache_file(sample, confidence)
            if cached.exists():
                result = json.loads(cached.read_text(encoding='utf-8'))
            else:
                result = evaluate(sample, confidence)
                cached.parent.mkdir(exist_ok=True)
                temporary = cached.with_suffix('.tmp')
                temporary.write_text(json.dumps(result, ensure_ascii=False), encoding='utf-8')
                temporary.replace(cached)
            with LOCK:
                RESULTS[sid] = result
                JOB['done'] += 1
    except Exception as exc:
        import traceback
        traceback.print_exc()
        with LOCK:
            JOB['error'] = str(exc)
    finally:
        with LOCK:
            JOB['running'] = False


def snapshot():
    with LOCK:
        categories = {}
        for sample in SAMPLES:
            for g in sample['gt']:
                categories.setdefault(g['label'], {'label': g['label'], 'total': 0, 'evaluated': 0, 'passed': 0, 'sum_iou': 0})['total'] += 1
        for result in RESULTS.values():
            for row in result['rows']:
                c = categories[row['label']]
                c['evaluated'] += 1
                c['passed'] += int(row['passed'])
                c['sum_iou'] += row['iou']
        values = list(categories.values())
        evaluated = sum(c['evaluated'] for c in values)
        return {'job': dict(JOB), 'model': str(ARGS.model), 'model_sha256': MODEL_SHA,
                'data': str(ARGS.data), 'confidence': CONF, 'threshold': 0.75,
                'image_count': len(SAMPLES), 'evaluated_images': len(RESULTS),
                'instances': sum(c['total'] for c in values), 'evaluated_instances': evaluated,
                'passed': sum(c['passed'] for c in values),
                'mean_iou': sum(c['sum_iou'] for c in values)/evaluated if evaluated else None,
                'categories': sorted(values, key=lambda c: c['label'].lower()),
                'samples': [{'id': s['id'], 'name': s['name'], 'classes': sorted({g['label'] for g in s['gt']}),
                             'iou': min(r['iou'] for r in RESULTS[s['id']]['rows']) if s['id'] in RESULTS and RESULTS[s['id']]['rows'] else None,
                             'passed': all(r['passed'] for r in RESULTS[s['id']]['rows']) if s['id'] in RESULTS else None}
                            for s in SAMPLES]}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def reply(self, payload, status=200, content_type='application/json; charset=utf-8'):
        if not isinstance(payload, bytes):
            payload = json.dumps(payload, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == '/':
            return self.reply((ROOT/'index.html').read_bytes(), content_type='text/html; charset=utf-8')
        if url.path == '/live':
            return self.reply((ROOT/'live.html').read_bytes(), content_type='text/html; charset=utf-8')
        if url.path == '/api/state':
            return self.reply(snapshot())
        if url.path == '/api/export':
            with LOCK:
                export = {'summary': snapshot(), 'results': list(RESULTS.values())}
            return self.reply(export)
        if url.path == '/api/export.csv':
            stream = io.StringIO()
            writer = csv.writer(stream)
            writer.writerow(['image', 'ground_truth_class', 'confidence', 'mask_iou', 'bbox_iou', 'passed_0.75', 'status'])
            with LOCK:
                for result in RESULTS.values():
                    for row in result['rows']:
                        writer.writerow([result['name'], row['label'], row['confidence'], row['iou'], row['bbox_iou'], row['passed'], row['status']])
            return self.reply(('\ufeff'+stream.getvalue()).encode(), content_type='text/csv; charset=utf-8')
        if url.path in ('/api/image', '/api/result'):
            try:
                sid = parse_qs(url.query)['id'][0]
                sample = SAMPLES[int(sid)]
                if sample['id'] != sid:
                    raise ValueError('Invalid sample ID')
            except (KeyError, ValueError, IndexError):
                return self.reply({'error': 'Unknown sample'}, 404)
            if url.path == '/api/image':
                return self.reply(sample['path'].read_bytes(), content_type={'.jpg':'image/jpeg','.png':'image/png','.webp':'image/webp'}.get(sample['path'].suffix.lower(),'application/octet-stream'))
            with LOCK:
                return self.reply({'width': sample['width'], 'height': sample['height'], 'gt': sample['gt'], 'result': RESULTS.get(sid)})
        return self.reply({'error': 'Not found'}, 404)

    def do_POST(self):
        global CONF
        if self.path not in ('/api/evaluate', '/api/live'):
            return self.reply({'error': 'Not found'}, 404)
        # Browser callers must originate on this local platform.
        origin = self.headers.get('Origin')
        if origin and origin not in (f'http://127.0.0.1:{ARGS.port}', f'http://localhost:{ARGS.port}'):
            return self.reply({'error': 'Origin rejected'}, 403)
        try:
            length = int(self.headers.get('Content-Length', '0'))
            limit = 2_000_000 if self.path == '/api/live' else 65536
            if not 0 < length <= limit:
                raise ValueError('Invalid request size')
            payload = json.loads(self.rfile.read(length))
            if not isinstance(payload, dict):
                raise ValueError('请求必须是 JSON 对象')
            confidence = float(payload.get('confidence', 0.25))
            if not 0.01 <= confidence <= 0.99:
                raise ValueError('Confidence must be between 0.01 and 0.99')
            if self.path == '/api/live':
                return self.evaluate_live(payload, confidence)
            ids = payload.get('ids', [s['id'] for s in SAMPLES])
            if not isinstance(ids, list) or not ids or any(not isinstance(i, str) or not i.isdigit() or int(i) >= len(SAMPLES) or SAMPLES[int(i)]['id'] != i for i in ids):
                raise ValueError('Invalid sample IDs')
            ids = list(dict.fromkeys(ids))
            with LOCK:
                if JOB['running']:
                    return self.reply({'error': '已有评测任务正在运行'}, 409)
                if confidence != CONF:
                    RESULTS.clear()
                CONF = confidence
                JOB.update(running=True, done=0, total=len(ids), error=None, current='正在加载模型')
                threading.Thread(target=worker, args=(ids, confidence), daemon=True).start()
            return self.reply({'ok': True})
        except (ValueError, TypeError) as exc:
            return self.reply({'error': str(exc)}, 400)

    def evaluate_live(self, payload, confidence):
        mode = payload.get('reference_mode', 'manual')
        if mode not in ('auto', 'manual'):
            return self.reply({'error': '参考模式无效'}, 400)
        try:
            encoded = base64.b64decode(payload.get('image', ''), validate=True)
        except (binascii.Error, ValueError, TypeError):
            return self.reply({'error': '图像编码无效'}, 400)
        if not encoded.startswith(b'\xff\xd8'):
            return self.reply({'error': '需要 JPEG 摄像头帧'}, 400)
        try:
            image = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR)
        except cv2.error:
            image = None
        if image is None or max(image.shape[:2]) > 1280:
            return self.reply({'error': '图像无效或超过 1280 像素边长'}, 400)
        height, width = image.shape[:2]
        reference = (live_reference(payload.get('reference', []), height, width)
                     if mode == 'manual' else [])
        with LOCK:
            offline_running = JOB['running']
        if offline_running or not MODEL_LOCK.acquire(blocking=False):
            return self.reply({'error': '模型忙，等待下一帧'}, 409)
        start = time.perf_counter()
        try:
            predictions = predict(image, confidence)
        except Exception as exc:
            return self.reply({'error': f'模型推理失败：{exc}'}, 500)
        finally:
            MODEL_LOCK.release()
        if mode == 'auto':
            rows, reference = match_live_templates(predictions)
            unmatched = [row['prediction_index'] for row in rows if row['iou'] is None]
        else:
            rows, unmatched = score_instances(reference, predictions, height, width)
        return self.reply({'width': width, 'height': height, 'predictions': predictions,
                           'rows': rows, 'unmatched_predictions': unmatched,
                           'reference_mode': mode, 'references': reference,
                           'milliseconds': round((time.perf_counter()-start)*1000, 1)})


def main():
    global ARGS, MODEL_SHA
    parser = argparse.ArgumentParser()
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--port', type=int, default=8772)
    ARGS = parser.parse_args()
    if not ARGS.model.is_file():
        raise SystemExit('Specified local model does not exist')
    MODEL_SHA = hashlib.sha256(ARGS.model.read_bytes()).hexdigest()
    load_samples()
    index_templates()
    for sample in SAMPLES:
        cached = cache_file(sample, CONF)
        if cached.exists():
            RESULTS[sample['id']] = json.loads(cached.read_text(encoding='utf-8'))
    print(f'IoU platform ready: http://127.0.0.1:{ARGS.port} | {len(SAMPLES)} images', flush=True)
    ThreadingHTTPServer(('127.0.0.1', ARGS.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
