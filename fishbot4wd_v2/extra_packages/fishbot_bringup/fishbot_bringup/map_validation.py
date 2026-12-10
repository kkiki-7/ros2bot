"""Validate ROS map metadata and raster structure before use."""
import math
from pathlib import Path
import struct
import zlib


def _finite_number(value, field):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise RuntimeError(f'map YAML field {field} must be a finite number')
    return float(value)


def _pgm_token(data, position):
    while position < len(data):
        if data[position] in b' \t\r\n\v\f':
            position += 1
        elif data[position] == ord('#'):
            newline = data.find(b'\n', position)
            position = len(data) if newline < 0 else newline + 1
        else:
            break
    start = position
    while position < len(data) and data[position] not in b' \t\r\n\v\f#':
        position += 1
    if start == position:
        raise RuntimeError('invalid PGM header: missing token')
    try:
        return data[start:position].decode('ascii'), position
    except UnicodeDecodeError as exc:
        raise RuntimeError('invalid PGM header: non-ASCII token') from exc


def _pgm_dimensions(data):
    magic, position = _pgm_token(data, 0)
    if magic not in ('P2', 'P5'):
        raise RuntimeError('unsupported map image: expected P2/P5 PGM or PNG')
    width_text, position = _pgm_token(data, position)
    height_text, position = _pgm_token(data, position)
    maxval_text, position = _pgm_token(data, position)
    try:
        width, height, maxval = int(width_text), int(height_text), int(maxval_text)
    except ValueError as exc:
        raise RuntimeError('invalid PGM header: dimensions and maxval must be integers') from exc
    if width <= 0 or height <= 0 or not 1 <= maxval <= 65535:
        raise RuntimeError('invalid PGM dimensions or maxval')
    samples = width * height

    if magic == 'P2':
        values = []
        while position < len(data):
            try:
                token, position = _pgm_token(data, position)
            except RuntimeError:
                break
            try:
                value = int(token)
            except ValueError as exc:
                raise RuntimeError('invalid P2 raster sample') from exc
            if not 0 <= value <= maxval:
                raise RuntimeError('P2 raster sample exceeds maxval')
            values.append(value)
        if len(values) != samples:
            raise RuntimeError('truncated or oversized P2 raster')
    else:
        if position >= len(data) or data[position] not in b' \t\r\n\v\f':
            raise RuntimeError('invalid P5 header separator')
        if data[position:position + 2] == b'\r\n':
            position += 2
        else:
            position += 1
        bytes_per_sample = 1 if maxval < 256 else 2
        raster_size = samples * bytes_per_sample
        if len(data) - position < raster_size:
            raise RuntimeError('truncated P5 raster')
        if len(data) - position > raster_size:
            raise RuntimeError('oversized P5 raster')
        raster = data[position:position + raster_size]
        if maxval < 255 and any(value > maxval for value in raster):
            raise RuntimeError('P5 raster sample exceeds maxval')
        if bytes_per_sample == 2 and maxval < 65535:
            if any(value[0] > maxval for value in struct.iter_unpack('>H', raster)):
                raise RuntimeError('P5 raster sample exceeds maxval')
    return width, height


def _png_dimensions(data):
    signature = b'\x89PNG\r\n\x1a\n'
    if not data.startswith(signature):
        raise RuntimeError('unsupported map image: expected P2/P5 PGM or PNG')
    position = len(signature)
    header = None
    idat = bytearray()
    seen_idat = False
    idat_ended = False
    palette = False
    ended = False
    while position < len(data):
        if position + 12 > len(data):
            raise RuntimeError('truncated PNG chunk header')
        length = struct.unpack_from('>I', data, position)[0]
        kind = data[position + 4:position + 8]
        chunk_start = position + 8
        chunk_end = chunk_start + length
        if chunk_end + 4 > len(data):
            raise RuntimeError('truncated PNG chunk')
        chunk = data[chunk_start:chunk_end]
        expected_crc = struct.unpack_from('>I', data, chunk_end)[0]
        if zlib.crc32(kind + chunk) & 0xffffffff != expected_crc:
            raise RuntimeError('PNG chunk CRC mismatch')
        if header is None and kind != b'IHDR':
            raise RuntimeError('PNG IHDR must be the first chunk')
        if kind == b'IHDR':
            if header is not None or length != 13:
                raise RuntimeError('invalid or duplicate PNG IHDR')
            header = struct.unpack('>IIBBBBB', chunk)
        elif kind == b'PLTE':
            if seen_idat or length == 0 or length % 3 or length > 768:
                raise RuntimeError('invalid PNG palette')
            palette = True
        elif kind == b'IDAT':
            if idat_ended:
                raise RuntimeError('PNG IDAT chunks must be consecutive')
            seen_idat = True
            idat.extend(chunk)
        elif kind == b'IEND':
            if length != 0 or not seen_idat:
                raise RuntimeError('invalid PNG IEND')
            ended = True
            position = chunk_end + 4
            break
        else:
            if seen_idat:
                idat_ended = True
            if kind[0] & 0x20 == 0:
                raise RuntimeError('unsupported critical PNG chunk: ' + kind.decode('ascii', 'replace'))
        if kind not in (b'IDAT', b'IEND') and seen_idat:
            idat_ended = True
        position = chunk_end + 4

    if not ended or position != len(data) or header is None or not idat:
        raise RuntimeError('incomplete PNG image')
    width, height, bit_depth, color_type, compression, filtering, interlace = header
    channels_by_type = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}
    channels = channels_by_type.get(color_type)
    valid_depths = {0: (1, 2, 4, 8, 16), 2: (8, 16), 3: (1, 2, 4, 8),
                    4: (8, 16), 6: (8, 16)}
    if (width <= 0 or height <= 0 or channels is None or bit_depth not in valid_depths[color_type]
            or compression != 0 or filtering != 0 or interlace not in (0, 1)):
        raise RuntimeError('invalid PNG image parameters')
    if color_type == 3 and not palette:
        raise RuntimeError('indexed PNG is missing its palette')

    if interlace == 0:
        row_bytes = (width * channels * bit_depth + 7) // 8
        expected_size = (row_bytes + 1) * height
    else:
        starts_x, starts_y = (0, 4, 0, 2, 0, 1, 0), (0, 0, 4, 0, 2, 0, 1)
        steps_x, steps_y = (8, 8, 4, 4, 2, 2, 1), (8, 8, 8, 4, 4, 2, 2)
        expected_size = 0
        for x0, y0, dx, dy in zip(starts_x, starts_y, steps_x, steps_y):
            pass_width = max(0, (width - x0 + dx - 1) // dx)
            pass_height = max(0, (height - y0 + dy - 1) // dy)
            if pass_width and pass_height:
                expected_size += ((pass_width * channels * bit_depth + 7) // 8 + 1) * pass_height
    try:
        decoded = zlib.decompress(bytes(idat))
    except zlib.error as exc:
        raise RuntimeError('invalid PNG compressed raster') from exc
    if len(decoded) != expected_size:
        raise RuntimeError('truncated or oversized PNG raster')
    return width, height


def validate_map_yaml(directory, yaml_path=None):
    """Validate map metadata, image path containment, and raster structure."""
    try:
        import yaml
    except ModuleNotFoundError as exc:
        raise RuntimeError('PyYAML is required for map validation') from exc

    directory = Path(directory).resolve()
    yaml_path = Path(yaml_path or directory / 'map.yaml')
    try:
        yaml_path = yaml_path.resolve()
        yaml_path.relative_to(directory)
    except (OSError, ValueError) as exc:
        raise RuntimeError('map YAML path escapes checkpoint directory') from exc
    if not yaml_path.is_file() or yaml_path.stat().st_size == 0:
        raise RuntimeError('missing or empty map YAML: ' + str(yaml_path))
    try:
        config = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        raise RuntimeError('invalid map YAML: ' + str(exc)) from exc
    if not isinstance(config, dict):
        raise RuntimeError('map YAML root must be a mapping')
    image_value = config.get('image')
    if not isinstance(image_value, str) or not image_value.strip():
        raise RuntimeError('map YAML field image must be a non-empty string')
    resolution = _finite_number(config.get('resolution'), 'resolution')
    if resolution <= 0:
        raise RuntimeError('map YAML field resolution must be > 0')
    origin = config.get('origin')
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise RuntimeError('map YAML field origin must contain exactly 3 numbers')
    for index, value in enumerate(origin):
        _finite_number(value, f'origin[{index}]')
    thresholds = {}
    for field in ('free_thresh', 'occupied_thresh'):
        if field in config:
            thresholds[field] = _finite_number(config[field], field)
            if not 0 <= thresholds[field] <= 1:
                raise RuntimeError(f'map YAML field {field} must be within [0, 1]')
    if (len(thresholds) == 2 and thresholds['free_thresh'] >= thresholds['occupied_thresh']):
        raise RuntimeError('map YAML free_thresh must be less than occupied_thresh')
    if 'negate' in config and (type(config['negate']) not in (bool, int) or config['negate'] not in (0, 1)):
        raise RuntimeError('map YAML field negate must be 0 or 1')
    if 'mode' in config and config['mode'] not in ('trinary', 'scale', 'raw'):
        raise RuntimeError('map YAML field mode is unsupported')

    image_path = Path(image_value)
    candidate = image_path if image_path.is_absolute() else yaml_path.parent / image_path
    try:
        candidate = candidate.resolve()
        candidate.relative_to(directory)
    except (OSError, ValueError) as exc:
        raise RuntimeError('map image path escapes checkpoint directory') from exc
    if not candidate.is_file() or candidate.stat().st_size == 0:
        raise RuntimeError('map image missing or empty: ' + str(candidate))
    image_data = candidate.read_bytes()
    if image_data.startswith(b'\x89PNG\r\n\x1a\n'):
        _png_dimensions(image_data)
    else:
        _pgm_dimensions(image_data)
    return yaml_path, candidate
