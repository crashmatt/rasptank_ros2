#!/usr/bin/env python3
"""Turn the guides into web pages. Run after changing a .md file, then open index.html.

Needs python3-markdown (sudo apt install python3-markdown). The .html files are generated: don't edit them.
"""
import html
from pathlib import Path
import re

import markdown

DOCS = Path(__file__).resolve().parent
# Page name: (source, one-line description for the front page)
GROUPS = [
    ('Use the robot', {
        'user-guide': ('../USER_GUIDE.md', 'Switch on, drive, move the arm, watch the camera and switch off safely.'),
    }),
    ('Hardware', {
        'hardware': ('hardware.md', 'Parts, pins, connectors, I2C addresses and power.'),
        'servos': ('servos.md', 'Channels, directions, limits and calibration of the arm and camera.'),
        'tracks': ('tracks.md', 'Motor driver, friction settings and heading hold.'),
        'imu-odometry': ('imu-odometry.md', 'Mounting, calibration, filters and position estimate.'),
        'sensors-camera': ('sensors-camera.md', 'Camera settings, ultrasonic sensor and line sensor.'),
        'display-leds': ('display-leds.md', 'Status display, RGB LEDs and how to set colours.'),
    }),
    ('Software', {
        'software': ('software.md', 'Packages, drivers, topics, start-up options and settings files.'),
        'pi-setup': ('pi-setup.md', 'Boot settings, permissions, services, network and updates.'),
        'design-notes': ('design-notes.md', "What is tested, what is estimated, and why it's built this way."),
    }),
    ('Install and test', {
        'readme': ('../README.md', 'Installation on the PC and the robot, calibration steps and roadmap.'),
        'testing': ('../TESTING.md', 'Mock hardware, simulation and automatic checks.'),
        'testing-scenarios': ('../TESTING_SCENARIOS.md', 'Step-by-step tests to try without the robot.'),
    }),
]
TITLES = {'README.md': 'Installation and reference'}  # where the heading doesn't suit a menu
PAGES = {name: page for _, group in GROUPS for name, page in group.items()}
BY_SOURCE = {(DOCS / source).resolve(): name for name, (source, _) in PAGES.items()}

TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title} - RaspTank</title>
<link rel="stylesheet" href="style.css">
</head>
<body>
<header><a href="index.html">RaspTank guides</a></header>
<div class="layout">
<nav aria-label="Guides">{nav}</nav>
<main>
{body}
</main>
</div>
</body>
</html>
"""


def fix_link(target, source):
    """Point links to other guides at their web pages, and make other paths relative to docs/."""
    if re.match(r'[a-z]+:|#', target):
        return target
    path, _, anchor = target.partition('#')
    full = (source.parent / path).resolve()
    if not full.exists():
        raise SystemExit(f'{source.name}: broken link to {target}')
    name = BY_SOURCE.get(full)
    new = f'{name}.html' if name else full.relative_to(DOCS, walk_up=True).as_posix()
    return new + ('#' + anchor if anchor else '')


def convert(source):
    text = source.read_text()
    body = markdown.markdown(text, extensions=['tables', 'fenced_code', 'toc', 'sane_lists'])
    body = re.sub(r'(href|src)="([^"]*)"',
                  lambda m: f'{m[1]}="{html.escape(fix_link(html.unescape(m[2]), source))}"', body)
    body = body.replace('<table>', '<div class="table"><table>').replace('</table>', '</table></div>')
    title = TITLES.get(source.name) or re.search(r'^# (.+)$', text, re.M)[1]
    return title, body


def main():
    pages = {name: convert((DOCS / source).resolve()) for name, (source, _) in PAGES.items()}

    def nav(current):
        out = ''
        for group, names in GROUPS:
            links = ''.join(
                '<li><a href="{0}.html"{1}>{2}</a></li>'.format(
                    n, ' aria-current="page"' if n == current else '', html.escape(pages[n][0]))
                for n in names)
            out += f'<h2>{group}</h2><ul>{links}</ul>'
        return out

    for name, (title, body) in pages.items():
        (DOCS / f'{name}.html').write_text(
            TEMPLATE.format(title=html.escape(title), nav=nav(name), body=body))

    front = '<h1>RaspTank guides</h1>\n<p>How to use the robot, and how it is wired, configured and built.</p>\n'
    for group, names in GROUPS:
        front += f'<h2>{group}</h2>\n<div class="cards">\n'
        for n, (_, description) in names.items():
            front += (f'<a class="card" href="{n}.html"><strong>{html.escape(pages[n][0])}</strong>'
                      f'<span>{html.escape(description)}</span></a>\n')
        front += '</div>\n'
    page = TEMPLATE.format(title='Guides', nav='', body=front)
    (DOCS / 'index.html').write_text(page.replace('<nav aria-label="Guides"></nav>\n', ''))
    print(f'Wrote index.html and {len(pages)} pages')


if __name__ == '__main__':
    main()
