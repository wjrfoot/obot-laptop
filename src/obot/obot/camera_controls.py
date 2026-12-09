"""Shared presentation helpers for the viewer controls."""

import cv2


def control_metrics(width, height):
    """Return shared spacing sized to the actual control-strip height."""
    margin = max(3, round(width * 0.018))
    gap = max(2, round(height * 0.025))
    header = max(14, round(height * 0.11))
    button_height = max(18, min(36, round(height * 0.16)))
    return margin, gap, header, button_height


def control_strip_height(width, height):
    """Reserve enough room for the four-row directional control group."""
    return max(124, round(width * 0.195), round(height * 0.26))


def button_text_width(label, height, maximum, padding=None):
    """Return a content-sized button width bounded by its available column."""
    scale = min(0.62, max(0.48, height / 38.0))
    text_width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0][0]
    pad = max(12, round(height * 0.55)) if padding is None else padding
    return min(maximum, max(height * 2, text_width + 2 * pad))


def fit_text(canvas, text, box, color=(235, 235, 235), scale=0.65, thickness=1):
    """Draw a single line centered inside a bounding box."""
    x0, y0, x1, y1 = box
    available_w = max(1, x1 - x0 - 8)
    available_h = max(1, y1 - y0 - 4)
    while scale > 0.1:
        (width, height), baseline = cv2.getTextSize(
            text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        if width <= available_w and height + baseline <= available_h:
            break
        scale *= 0.9
    x = x0 + max(0, (x1 - x0 - width) // 2)
    y = y0 + max(height, (y1 - y0 + height - baseline) // 2)
    cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                scale, color, thickness, cv2.LINE_AA)


def _rounded_rectangle(canvas, box, fill, edge, radius, thickness):
    x0, y0, x1, y1 = box
    if x1 <= x0 or y1 <= y0:
        return
    radius = min(radius, (x1 - x0) // 2, (y1 - y0) // 2)
    if radius <= 1:
        cv2.rectangle(canvas, (x0, y0), (x1 - 1, y1 - 1), fill, -1)
        cv2.rectangle(canvas, (x0, y0), (x1 - 1, y1 - 1), edge, thickness)
        return

    cv2.rectangle(canvas, (x0 + radius, y0), (x1 - radius - 1, y1 - 1), fill, -1)
    cv2.rectangle(canvas, (x0, y0 + radius), (x1 - 1, y1 - radius - 1), fill, -1)
    for cx, cy in ((x0 + radius, y0 + radius), (x1 - radius - 1, y0 + radius),
                   (x0 + radius, y1 - radius - 1), (x1 - radius - 1, y1 - radius - 1)):
        cv2.circle(canvas, (cx, cy), radius, fill, -1)

    cv2.line(canvas, (x0 + radius, y0), (x1 - radius - 1, y0), edge, thickness)
    cv2.line(canvas, (x0 + radius, y1 - 1), (x1 - radius - 1, y1 - 1), edge, thickness)
    cv2.line(canvas, (x0, y0 + radius), (x0, y1 - radius - 1), edge, thickness)
    cv2.line(canvas, (x1 - 1, y0 + radius), (x1 - 1, y1 - radius - 1), edge, thickness)
    arcs = ((180, 270, x0, y0), (270, 360, x1 - 2 * radius - 1, y0),
            (90, 180, x0, y1 - 2 * radius - 1),
            (0, 90, x1 - 2 * radius - 1, y1 - 2 * radius - 1))
    for start, end, x, y in arcs:
        cv2.ellipse(canvas, (x + radius, y + radius), (radius, radius),
                    0, start, end, edge, thickness, cv2.LINE_AA)


def push_button(canvas, box, label, *, enabled=True, primary=False, active=False,
                selected=False, pressed=False, hovered=False, stop=False,
                stop_active=False):
    """Draw a rounded, state-coded button with a centered readable label."""
    if not enabled:
        fill, edge, ink = (80, 80, 80), (115, 115, 115), (165, 165, 165)
    elif stop:
        fill = (0, 0, 225) if stop_active else (0, 0, 115)
        edge, ink = (90, 90, 245), (255, 255, 255)
    elif active:
        fill, edge, ink = (210, 105, 25), (245, 180, 90), (255, 255, 255)
    elif pressed:
        fill, edge, ink = (48, 48, 48), (175, 175, 175), (255, 255, 255)
    elif selected:
        fill, edge, ink = (40, 135, 45), (115, 225, 125), (255, 255, 255)
    elif hovered:
        fill, edge, ink = (110, 110, 110), (230, 230, 230), (255, 255, 255)
    elif primary:
        fill, edge, ink = (75, 75, 75), (170, 155, 110), (255, 255, 255)
    else:
        fill, edge, ink = (72, 72, 72), (170, 170, 170), (245, 245, 245)
    height = box[3] - box[1]
    radius = max(4, min(12, round(height * 0.24)))
    _rounded_rectangle(canvas, box, fill, edge, radius,
                       2 if active or stop_active else 1)
    fit_text(canvas, label, box, ink, scale=0.62,
             thickness=2 if active or selected or stop_active else 1)


def status_color(message):
    """Choose a consistent color from the message lifecycle, not its source."""
    text = (message or '').upper()
    if any(token in text for token in ('ERROR', 'FAILED', 'FAULT', 'REJECTED',
                                       'UNAVAILABLE', 'LOST', 'UNKNOWN')):
        return (45, 55, 245)
    if any(token in text for token in ('CANCEL', 'STOP', 'WAIT', 'PENDING',
                                       'INTERRUPT', 'STOPPING')):
        return (0, 190, 255)
    if any(token in text for token in ('COMPLETE', 'SUCCESS', 'CLEARED')):
        return (70, 220, 100)
    if any(token in text for token in ('ACTIVE', 'REQUEST', 'DRIVING',
                                       'TURNING', 'SPRAYING')):
        return (235, 150, 45)
    return (225, 225, 225)
