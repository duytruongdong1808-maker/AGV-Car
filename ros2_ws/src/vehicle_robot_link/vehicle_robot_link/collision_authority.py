"""Host-local collision evaluation and unresolved Nav2 request ownership."""


class CollisionAuthority:
    def __init__(self):
        self.sample = None
        self.retired = set()

    def observe(self, sample, now):
        if not sample.instance or not 0 <= now - sample.steady_ns <= 250_000_000:
            return
        previous = self.sample
        if sample.instance in self.retired:
            return
        if previous is not None:
            if sample.instance != previous.instance:
                self.retired.add(previous.instance)
            elif sample.sequence <= previous.sequence or sample.stop_epoch < previous.stop_epoch:
                return
        self.sample = sample

    def current(self, now):
        sample = self.sample
        if sample and sample.clear and 0 <= now - sample.steady_ns <= 250_000_000:
            return sample.instance, sample.stop_epoch
        return None


class GoalFence:
    """Leave evidence on process death or indeterminate backend completion."""

    def __init__(self, path):
        self.path = path
        self.owned = False

    def acquire(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.touch(mode=0o600, exist_ok=False)
        except OSError:
            return False
        self.owned = True
        return True

    def release(self):
        if self.owned:
            self.path.unlink()
            self.owned = False
