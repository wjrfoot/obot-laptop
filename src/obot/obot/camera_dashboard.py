"""Operator-priority telemetry panel beneath the rear camera."""

import math

import cv2
import numpy as np

from .camera_controls import button_text_width, push_button, status_color
from .camera_units import display_linear


SPACEBAR_REMINDER = 'SPACEBAR — STOP ALL'


def _number(value, digits=2):
    return '--' if value is None else f'{value:+.{digits}f}'


def _draw_spacebar_reminder(panel, y0, y1, width, scale, color):
    """Render the reminder with an em dash using OpenCV's ASCII-only font."""
    left, right = 'SPACEBAR', 'STOP ALL'
    thickness = 2
    gap = max(4, round(width * 0.012))
    dash_width = max(8, round(scale * 18))
    while scale > 0.1:
        (left_w, text_h), baseline = cv2.getTextSize(
            left, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        right_w = cv2.getTextSize(
            right, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][0]
        total_w = left_w + 2 * gap + dash_width + right_w
        if total_w <= width - 18 and text_h + baseline <= y1 - y0 - 2:
            break
        scale *= 0.9
        dash_width = max(8, round(scale * 18))
    x = (width - total_w) // 2
    y = y0 + max(text_h, (y1 - y0 + text_h - baseline) // 2)
    cv2.putText(panel, left, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                scale, color, thickness, cv2.LINE_AA)
    dash_x = x + left_w + gap
    dash_y = y - text_h // 2
    cv2.line(panel, (dash_x, dash_y), (dash_x + dash_width, dash_y),
             color, thickness, cv2.LINE_AA)
    cv2.putText(panel, right, (dash_x + dash_width + gap, y),
                cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv2.LINE_AA)


def _draw_row(panel, text, y0, y1, width, scale, color, *, bold=False, centered=False):
    available_w = max(1, width - 18)
    thickness = 2 if bold else 1
    while scale > 0.1:
        (text_w, text_h), baseline = cv2.getTextSize(
            text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        if text_w <= available_w and text_h + baseline <= y1 - y0 - 2:
            break
        scale *= 0.9
    x = max(8, (width - text_w) // 2) if centered else 8
    y = y0 + max(text_h, (y1 - y0 + text_h - baseline) // 2)
    cv2.putText(panel, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                scale, color, thickness, cv2.LINE_AA)


def render_dashboard(width, height, data):
    """Return a dashboard panel and image-coordinate hitboxes."""
    panel = np.full((height, width, 3), (29, 29, 29), dtype=np.uint8)
    if width < 80 or height < 90:
        return panel, {}

    margin = max(4, round(width * 0.035))
    button_h = max(22, min(42, round(height * 0.105)))
    button_top = height - margin - button_h
    buttons = [
        ('reset', 'RESET ORIGIN'),
        ('clear', 'CLEAR PATH'),
    ]
    gap = max(8, round(width * 0.05))
    button_widths = [
        button_text_width(label, button_h, (width - 2 * margin - gap) // 2)
        for _, label in buttons
    ]
    centers = (width // 2 - gap // 2 - button_widths[0] // 2,
               width // 2 + gap // 2 + button_widths[1] // 2)
    hitboxes = {}
    for (name, label), button_width, center in zip(buttons, button_widths, centers):
        x0 = center - button_width // 2
        box = (x0, button_top, x0 + button_width, height - margin)
        push_button(panel, box, label,
                    hovered=data.get('hovered_button') == name)
        hitboxes[name] = box

    project_lines = (
        ('Fumigation Spray Robot', 0.66, 2, (245, 245, 245)),
        ('D Brabec / W Rust', 0.53, 1, (220, 220, 220)),
        ('USDA Manhattan, KS', 0.53, 1, (220, 220, 220)),
        ('SPACEBAR — STOP ALL', 0.48, 2, (100, 205, 255)),
    )
    project_height = min(round(height * 0.24), max(54, round(width * 0.24)))
    row_h = project_height / len(project_lines)
    for index, (text, scale, _thickness, color) in enumerate(project_lines):
        y0, y1 = round(index * row_h), round((index + 1) * row_h)
        if text == SPACEBAR_REMINDER:
            _draw_spacebar_reminder(panel, y0, y1, width, scale, color)
        else:
            _draw_row(panel, text, y0, y1, width, scale, color,
                      bold=index == 0, centered=True)
    cv2.line(panel, (margin, project_height), (width - margin, project_height),
             (90, 90, 90), 1)

    cmd = data.get('command')
    actual = data.get('actual')
    units = data.get('units', 'm')
    wheels = data.get('wheels') or {}
    source = data.get('source', 'odom')
    pose = data.get('position')
    health = data.get('health')
    watchdog_label, watchdog_color = {
        'NORMAL': ('NORMAL', (70, 220, 90)),
        'RECOVERING': ('RECOVERING', (0, 190, 255)),
        'FAULT': ('FAULT', (40, 45, 255)),
        'NO_DATA': ('NO DATA', (40, 45, 255)),
        None: ('NO DATA', (40, 45, 255)),
    }.get(health, ('NO DATA', (40, 45, 255)))

    status = data.get('operating_status', 'COMMUNICATION LOST')
    rows = [
        ('OPERATING STATUS  ' + status, 'status', status_color(status)),
        ('WATCHDOG  ' + watchdog_label, 'watchdog', watchdog_color),
        (f'POSITION  {source.upper()}', 'heading', (180, 195, 205)),
        ((f'X {_number(display_linear(pose[0], units))} {units}   '
          f'Y {_number(display_linear(pose[1], units))} {units}')
         if pose is not None else f'X -- {units}   Y -- {units}', 'value', None),
        (f'HEADING  {_number(math.degrees(pose[2]), 1)} deg'
         if pose is not None else 'HEADING  --', 'value', None),
        ('DC BUS VOLTAGE', 'heading', (180, 195, 205)),
        (f'LEFT  {_number(data.get("voltage_left"), 1)} V    '
         f'RIGHT  {_number(data.get("voltage_right"), 1)} V', 'value', None),
        ('MOTION  CMD / ACTUAL', 'heading', (180, 195, 205)),
        (f'LINEAR  {_number(display_linear(cmd[0] if cmd else None, units))} / '
         f'{_number(display_linear(actual[0] if actual else None, units))} {units}/s',
         'value', None),
        (f'ANGULAR  {_number(cmd[1] if cmd else None)} / '
         f'{_number(actual[1] if actual else None)} rad/s', 'value', None),
        (f"WHEEL RPM  L {_number(wheels.get('left'), 1)}"
         f"  R {_number(wheels.get('right'), 1)}", 'value', None),
        (f'POSITION SOURCE  [{source.upper()} v]', 'source', (185, 210, 230)),
    ]
    if data.get('source_menu'):
        rows.append(('', 'menu', None))
    notice = data.get('notice')
    if notice:
        rows.append((notice, 'notice', status_color(notice)))

    content_top = project_height + margin // 2
    content_bottom = button_top - margin
    row_height = max(1.0, (content_bottom - content_top) / len(rows))
    row_boxes = {}
    for index, (text, kind, color) in enumerate(rows):
        y0 = round(content_top + index * row_height)
        y1 = round(content_top + (index + 1) * row_height)
        if kind == 'heading':
            scale, color, bold = 0.47, color, True
        elif kind == 'status':
            scale, color, bold = 0.66, status_color(status), True
        elif kind == 'watchdog':
            scale, bold = 0.54, True
        elif kind == 'notice':
            scale, bold = 0.56, True
        else:
            scale, bold = 0.53, kind == 'source'
        if kind != 'menu':
            _draw_row(panel, text, y0, y1, width, scale,
                      color or (225, 225, 225), bold=bold)
        if kind in ('source', 'menu'):
            row_boxes[kind] = (0, y0, width, y1)
        if kind in ('heading', 'watchdog') and index:
            cv2.line(panel, (margin, y0), (width - margin, y0), (48, 48, 48), 1)

    if 'source' in row_boxes:
        hitboxes['source'] = row_boxes['source']
    if data.get('source_menu') and 'menu' in row_boxes:
        x0, y0, x1, y1 = row_boxes['menu']
        menu_gap = max(3, margin // 2)
        half = (x1 - x0 - 2 * margin - menu_gap) // 2
        for index, (name, label) in enumerate((('odom', 'ODOM'), ('map', 'MAP'))):
            left = margin + index * (half + menu_gap)
            box = (left, y0, left + half, y1)
            push_button(panel, box, label, selected=name == source,
                        hovered=data.get('hovered_button') == name)
            hitboxes[name] = box
    return panel, hitboxes
