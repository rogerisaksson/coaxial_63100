"""A sound into a FLAC file and out of it, no bit lost (RFC 9639): the crafts' as the bench has them.

    flac.written(path, sound, rate)      # floats within one either way, a row a sample, a column an ear: 24 bits each
    flac.said(path)                      # the file's own word of what it holds, MD5 of its samples: `digest` of the sound itself
    flac.read(path)                      # (its samples, whole numbers, its rate) of a file written here

A frame holds a block of the engine's; each ear's samples as what the best of FLAC's five fixed predictors leaves over, in
PARTS parts as wide as each part's largest (the format's own way out of its code, a tenth longer than that one here).
"""
import hashlib

import numpy as np

#: A frame's samples, and the parts what its predictor leaves is laid in: 2 to the ORDER.
FRAME, ORDER = 480, 3
PARTS, BITS, WHOLE = 1 << ORDER, 24, (1 << 23) - 1
#: The widths of what stands before a predictor's rest - the rest's kind and its parts' order -, and before each part.
KIND, PART = 6, 9
#: A file's own word of itself: its bytes, where among the file's it tells the samples' digest, and where the frames begin; in the
#: word of eight before that digest, the bits its rate, its ears and its samples' bits begin at, over how many samples there are.
INFO, MD5_AT, FRAMES_AT, RATE_AT, EARS_AT, BITS_AT = 34, 26, 42, 44, 41, 36
#: The most bytes of a frame's head.
HEAD = 11
#: What a frame's head and its whole are told by: a cyclic sum's bits and its polynomial's.
HEAD_SUM, FRAME_SUM = (8, 0x07), (16, 0x8005)
#: The most frames whose number the format's bytes tell as UTF-8 does: nine minutes.
MOST = 0xd800


def _sums(rows, bits, poly):
    """The cyclic sum of each row of bytes, `bits` wide; zeros before a row's own bytes add nothing."""
    table = np.arange(256, dtype=np.uint32) << (bits - 8)
    for _ in range(8):
        table = ((table << 1) ^ np.where(table >> (bits - 1) & 1, poly, 0)) & ((1 << bits) - 1)
    out = np.zeros(len(rows), np.uint32)
    for column in rows.T:
        out = ((out << 8) ^ table[(out >> (bits - 8)) ^ column]) & ((1 << bits) - 1)
    return out


def _predicted(x):
    """(each frame's and ear's best fixed predictor's order, what it leaves of `x`: its first samples as they are)."""
    left, orders = [x], range(5)
    for _ in orders[1:]:
        left.append(np.diff(left[-1], axis=2, prepend=0))
    warm = np.arange(FRAME)
    cost = np.stack([np.abs(np.where(warm < 4, 0, rest)).sum(axis=2) for rest in left])
    order = np.argmin(cost, axis=0)[..., None]
    rest = np.choose(order, left)
    return order, np.where(warm < order, x, rest)


def _laid(x):
    """(each value of a frame's ears, how many bits it takes, where in its ear's bits it ends; an ear's bits)."""
    order, rest = _predicted(x)
    warm, at = np.arange(FRAME) < order, np.arange(FRAME) // (FRAME // PARTS)
    size = np.where(warm, 0, np.where(rest < 0, -1 - rest, rest)).reshape(*rest.shape[:2], PARTS, -1).max(axis=3)
    wide = 1 + np.ceil(np.log2(size + 1.0)).astype(np.int64)
    widths = np.where(warm, BITS, np.take_along_axis(wide, np.broadcast_to(at, rest.shape), axis=2))
    ends = 8 + np.cumsum(widths, axis=2) + np.where(warm, 0, KIND + PART * (at + 1))
    heads = np.stack([np.full(order.shape[:2], 8), 8 + BITS * order[..., 0] + KIND], 2)
    parts = ends[..., ::FRAME // PARTS] - widths[..., ::FRAME // PARTS]
    parts[..., 0] = heads[..., 1] + PART
    values = np.concatenate([rest, (8 + order) << 1, np.full_like(order, ORDER), (15 << 5) | wide], 2)
    return (values, np.concatenate([widths, np.full_like(order, 8), np.full_like(order, KIND), np.full_like(wide, PART)], 2),
            np.concatenate([ends, heads, parts], 2), ends[..., -1])


def _heads(count, ears):
    """Each frame's head's bytes, a row right-aligned, and how many: its size, its ears and its number, summed."""
    rows, sizes = np.zeros((count, HEAD), np.uint8), np.zeros(count, np.int64)
    for n in range(count):
        said = bytes((0xff, 0xf8, 0x70, ((ears - 1) << 4) | 0xc)) + chr(n).encode('utf-8') + (FRAME - 1).to_bytes(2, 'big')
        rows[n, HEAD - 1 - len(said):HEAD - 1], sizes[n] = np.frombuffer(said, np.uint8), len(said) + 1
    rows[:, -1] = _sums(rows[:, :-1], *HEAD_SUM)
    return rows, sizes


def samples(sound):
    """The `sound` in whole numbers of BITS bits."""
    return np.rint(np.clip(np.asarray(sound, float), -1.0, 1.0) * WHOLE).astype(np.int64)


def digest(sound):
    """What a file of the `sound` says of it."""
    return hashlib.md5(samples(sound).astype('<i4').view(np.uint8).reshape(-1, 4)[:, :3].tobytes(), usedforsecurity=False).hexdigest()


def written(path, sound, rate):
    """The `sound` in the file `path`."""
    x = samples(sound)
    count, ears = len(x) // FRAME, x.shape[1]
    if len(x) % FRAME or not 0 < count < MOST:
        raise ValueError('%d samples: a file here holds 1 to %d frames of %d' % (len(x), MOST - 1, FRAME))
    values, widths, ends, bits = _laid(x.reshape(count, FRAME, ears).transpose(0, 2, 1))
    heads, sizes = _heads(count, ears)
    body = (bits.sum(axis=1) + 7) // 8
    starts = np.concatenate([[0], np.cumsum(sizes + body + 2)])
    before = 8 * (starts[:-1] + sizes)[:, None] + np.cumsum(bits, axis=1) - bits
    lanes = np.zeros(8 * int(starts[-1]), np.uint8)
    values, widths, ends = values.ravel(), widths.ravel(), (before[..., None] + ends).ravel()
    for bit in range(int(widths.max())):
        on = widths > bit
        lanes[ends[on] - 1 - bit] = values[on] >> bit & 1
    out = np.packbits(lanes)
    for n in range(count):
        out[starts[n]:starts[n] + sizes[n]] = heads[n, HEAD - sizes[n]:]
    whole = sizes + body
    back = np.arange(-int(whole.max()), 0) + whole[:, None]
    summed = _sums(np.where(back >= 0, out[starts[:-1, None] + np.maximum(back, 0)], 0), *FRAME_SUM)
    out[starts[1:] - 2], out[starts[1:] - 1] = summed >> 8, summed & 255
    told = (rate << RATE_AT) | ((ears - 1) << EARS_AT) | ((BITS - 1) << BITS_AT) | len(x)
    with open(path, 'wb') as f:
        f.write(b'fLaC' + bytes((0x80, 0, 0, INFO)) + 2 * FRAME.to_bytes(2, 'big') + bytes(6) + told.to_bytes(8, 'big'))
        f.write(bytes.fromhex(digest(sound)) + out.tobytes())


def said(path):
    """What the file at `path` says its samples' MD5 is."""
    with open(path, 'rb') as f:
        return f.read(FRAMES_AT)[MD5_AT:].hex()


def _numbers(lanes, wide, count):
    """`count` whole numbers `wide` bits each off the `lanes`' first."""
    rows = lanes[:wide * count].reshape(count, wide).astype(np.int64)
    return (rows << np.arange(wide - 1, -1, -1)).sum(axis=1) - (rows[:, 0] << wide)


def _ear(lanes, at):
    """(an ear's samples of the frame whose bits begin `at` in `lanes`, where they end)."""
    order = int(_numbers(lanes[at:], 8, 1)[0] >> 1) - 8
    first, rest = _numbers(lanes[at + 8:], BITS, order), []
    at += 8 + BITS * order + KIND
    for part in range(PARTS):
        wide, count = int(_numbers(lanes[at + 4:], PART - 4, 1)[0]) & 31, FRAME // PARTS - (order if part == 0 else 0)
        rest.append(_numbers(lanes[at + PART:], wide, count))
        at += PART + wide * count
    x = np.concatenate(rest)
    for k in range(order - 1, -1, -1):
        x = np.diff(first, n=k)[-1] + np.cumsum(x)
    return np.concatenate([first, x]), at


def read(path):
    """(the samples of a file `written` here, a row a sample, its rate)."""
    with open(path, 'rb') as f:
        head, body = f.read(FRAMES_AT), np.frombuffer(f.read(), np.uint8)
    told = int.from_bytes(head[18:MD5_AT], 'big')
    ears, count, lanes, at, out = (told >> EARS_AT & 7) + 1, (told & ((1 << BITS_AT) - 1)) // FRAME, np.unpackbits(body), 0, []
    for n in range(count):
        at += 8 * (4 + len(chr(n).encode('utf-8')) + 3)
        frame = []
        for _ in range(ears):
            x, at = _ear(lanes, at)
            frame.append(x)
        out.append(np.stack(frame, 1))
        at = -(-at // 8) * 8 + 16
    return np.concatenate(out), told >> RATE_AT
