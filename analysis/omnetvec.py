"""
omnetvec.py -- minimal readers for OMNeT++ 5 text result files (.vec, .sca).

    vecs = read_vec('run.vec')       # {(module, name): (t ndarray, v ndarray)}
    scas = read_sca('run.sca')       # {(module, name): value}
"""
import numpy as np


def read_vec(path):
    """Parse an OMNeT++ .vec file (ETV format) into numpy arrays."""
    decl = {}                      # vector id -> (module, name)
    data = {}                      # vector id -> list of (t, v)
    with open(path) as f:
        for line in f:
            if line.startswith('vector '):
                p = line.split()
                decl[p[1]] = (p[2], p[3])
                data[p[1]] = []
            elif line and line[0].isdigit():
                p = line.split()
                if p[0] in data and len(p) >= 4:
                    data[p[0]].append((float(p[2]), float(p[3])))
    out = {}
    for vid, key in decl.items():
        arr = np.array(data[vid]) if data[vid] else np.zeros((0, 2))
        out[key] = (arr[:, 0], arr[:, 1])
    return out


def read_sca(path):
    """Parse scalar lines of an OMNeT++ .sca file."""
    out = {}
    with open(path) as f:
        for line in f:
            if line.startswith('scalar '):
                p = line.split()
                try:
                    out[(p[1], p[2])] = float(p[3])
                except ValueError:
                    pass
    return out
