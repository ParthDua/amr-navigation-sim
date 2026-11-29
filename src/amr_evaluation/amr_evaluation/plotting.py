"""Optional matplotlib import. Plots are skipped (with a message) if matplotlib is missing."""


def get_pyplot():
    """Return matplotlib.pyplot with a file-only backend, or None if matplotlib is missing."""
    try:
        import matplotlib
        matplotlib.use('Agg')   # write PNG files; no window, works without a display
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib is not installed: skipping the plot (tables are still written).')
        return None
    return plt
