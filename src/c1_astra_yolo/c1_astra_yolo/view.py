import cv2
import numpy as np


def draw(bgr, result, decision, cfg, offsets, simulated):
    canvas = bgr.copy()
    for box in result.boxes:
        x, y, r, b = (int(v) for v in box.box)
        colour = (45, 220, 255) if box.black >= cfg.min_black_fraction else (130, 130, 130)
        cv2.rectangle(canvas, (x, y), (r, b), colour, 2)
        label = f'{box.label} {box.score:.2f}  dark {box.black:.0%}'
        cv2.putText(canvas, label, (x, max(16,y-8)), cv2.FONT_HERSHEY_SIMPLEX,
                    .46, colour, 1, cv2.LINE_AA)
    for groups, colour in [(result.projections, (255, 115, 60)),
                           (result.accepted, (80, 255, 60))]:
        for points in groups:
            for u, v in points:
                if 0 <= u < canvas.shape[1] and 0 <= v < canvas.shape[0]:
                    cv2.circle(canvas, (round(u), round(v)), 3, colour, -1)
    status = decision.reason
    if offsets is None:
        labels = [box.label for box in result.boxes if box.black >= cfg.min_black_fraction]
        seen = ', '.join(labels[:3]) if labels else 'no black target'
        status = 'RGB ONLY   |   STOP   |   ' + decision.reason
        detail = 'YOLO: ' + seen + '   |   no C1 range'
    else:
        detail = 'scan/rgb %.1f ms    rgb/depth %.1f ms' % offsets
    if decision.target and offsets is not None:
        obj = decision.target
        status = (f'#{decision.track_id}  {decision.direction}  {obj.bearing:+.1f} deg'
                  f'  C1 {obj.distance:.3f} m  move {decision.move:.3f} m')
    cv2.rectangle(canvas, (0,0), (canvas.shape[1],60), (25, 25, 25), -1)
    cv2.putText(canvas, ('SIM ' if simulated else '') + status, (9,22),
                cv2.FONT_HERSHEY_SIMPLEX, .53, (90,230,140) if decision.target
                else (90,145,255), 1, cv2.LINE_AA)
    cv2.putText(canvas, detail,
                (9,47), cv2.FONT_HERSHEY_SIMPLEX, .46, (215,215,215), 1, cv2.LINE_AA)
    return np.ascontiguousarray(canvas)
