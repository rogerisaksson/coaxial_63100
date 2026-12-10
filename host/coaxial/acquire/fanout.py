"""One ring, many readers, each with its own place in it."""
import threading


class Fanout:

    """A circular buffer of fixed-size records, read by cursor."""

    def __init__(self, stride, capacity):
        self.stride = int(stride)
        if self.stride <= 0:
            raise ValueError('Fanout stride must be >= 1, got %d' % self.stride)
        self.capacity = max(1, int(capacity))
        self._buf = bytearray(self.stride * self.capacity)
        self._lock = threading.Lock()
        #: Sequence of the NEXT record to be written. Also the count of
        #: everything ever written, which is what a cursor compares to.
        self.head = 0
        #: Records the writer has overwritten before anybody read them.
        #: Not per reader - this is the ring's own high-water damage.
        self.overwritten = 0

    # -- the writer -------------------------------------------------------

    def put(self, blob):
        """Append whole records from `blob`. Returns how many went in."""
        if not blob:
            return 0
        stride, cap = self.stride, self.capacity
        n = len(blob) // stride
        if n <= 0:
            return 0
        view = memoryview(blob)
        with self._lock:
            keep = min(n, cap)
            src = view[(n - keep) * stride:n * stride]
            start = (self.head + (n - keep)) % cap
            first = min(keep, cap - start)
            at0, len0 = start * stride, first * stride
            self._buf[at0:at0 + len0] = src[:len0]
            rem = (keep - first) * stride
            if rem:
                self._buf[:rem] = src[len0:len0 + rem]
            self.head += n
            if self.head > cap:
                self.overwritten = max(self.overwritten, self.head - cap)
        return n

    # -- the readers ------------------------------------------------------

    @property
    def oldest(self):
        """Sequence of the oldest record still in the ring."""
        return max(0, self.head - self.capacity)

    def take(self, cursor, most=0):
        """Records from `cursor` on. (blob, first, lost, next)."""
        stride, cap = self.stride, self.capacity
        with self._lock:
            head, oldest = self.head, max(0, self.head - cap)
            start = max(int(cursor), oldest)
            lost = max(0, oldest - int(cursor))
            available = head - start
            if most > 0:
                available = min(available, int(most))
            if available <= 0:
                return b'', start, lost, start
            idx = start % cap
            first = min(available, cap - idx)
            at0, len0 = idx * stride, first * stride
            rem = (available - first) * stride
            if not rem:
                blob = bytes(self._buf[at0:at0 + len0])
            else:
                out = bytearray(len0 + rem)
                out[:len0] = self._buf[at0:at0 + len0]
                out[len0:] = self._buf[:rem]
                blob = bytes(out)
            return blob, start, lost, start + available

    def state(self):
        """What the ring holds, for anyone asking about it."""
        with self._lock:
            return {'stride': self.stride, 'capacity': self.capacity,
                    'head': self.head, 'oldest': max(0, self.head - self.capacity),
                    'held': min(self.head, self.capacity),
                    'overwritten': self.overwritten}
