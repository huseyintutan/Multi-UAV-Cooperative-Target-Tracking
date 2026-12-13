"""Just enough of harfang to import the simulator modules where it is not installed (CI, Linux)."""
import sys
import types


class Anything:
    def __init__(self, *args, **kwargs):
        pass

    def __call__(self, *args, **kwargs):
        return Anything()

    def __getattr__(self, name):
        return Anything()

    def __mul__(self, other):
        return Anything()

    __rmul__ = __add__ = __radd__ = __sub__ = __rsub__ = __truediv__ = __neg__ = __mul__

    def __iter__(self):
        return iter(())

    def __int__(self):
        return 0

    def __index__(self):
        return 0

    def __float__(self):
        return 0.0


def install():
    """Puts the stub in place unless the real harfang can be imported."""
    try:
        import harfang  # noqa: F401
    except ImportError:
        module = types.ModuleType("harfang")
        module.__getattr__ = lambda name: Anything()
        sys.modules["harfang"] = module
