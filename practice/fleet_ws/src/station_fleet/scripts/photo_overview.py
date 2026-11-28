"""Create the two-column equipment photo sheet from one patrol's manifest."""
import csv
from pathlib import Path
from tempfile import NamedTemporaryFile

from PIL import Image, ImageDraw, ImageFont, ImageOps


def save_overview(directory):
    with (directory / 'photos.csv').open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError('当前巡检还没有照片')

    font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', size=18, index=2)
    width, height = 455, 256
    captions = []
    for row in rows:
        lines = ['']
        for char in f"{row['order']}   {row['id']}   {row['equipment']}":
            if font.getlength(lines[-1] + char) > width - 8:
                lines.append('')
            lines[-1] += char
        captions.append(lines)

    heights = [height + 17 + 24 * max(map(len, captions[i:i+2]))
               for i in range(0, len(rows), 2)]
    sheet = Image.new('RGB', (948, 16 + sum(heights)), '#f4f6f5')
    draw = ImageDraw.Draw(sheet)
    y = 8
    for index, row in enumerate(rows):
        x = 10 + (index % 2) * 472
        with Image.open(directory / row['photo']) as photo:
            tile = ImageOps.pad(photo.convert('RGB'), (width, height),
                                method=Image.Resampling.LANCZOS, color='#f4f6f5')
            sheet.paste(tile, (x, y))
        for line_no, line in enumerate(captions[index]):
            draw.text((x + 4, y + height + 10 + 24 * line_no), line,
                      fill='#21343d', font=font, anchor='lt')
        if index % 2:
            y += heights[index // 2]

    target = directory / 'photos-preview.jpg'
    with NamedTemporaryFile(dir=directory, suffix='.jpg', delete=False) as tmp:
        temp_path = Path(tmp.name)
    try:
        sheet.save(temp_path, format='JPEG', quality=92)
        temp_path.replace(target)
    finally:
        temp_path.unlink(missing_ok=True)
    return target
