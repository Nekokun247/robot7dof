// Top-face refinement: keep OpenCV's interpolation and the Python search.
// Fuse the temporary arrays around remap. All geometry is in double precision.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace {
struct Inputs {
    Py_buffer views[6]{};
    ~Inputs() {
        for (auto &v : views) if (v.obj) PyBuffer_Release(&v);
    }

    template<class T>
    const T *read(int i, PyObject *obj, const char *format, int elements) {
        auto &v = views[i];
        if (PyObject_GetBuffer(obj, &v, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT)) return nullptr;
        if (!v.format || std::strcmp(v.format, format) ||
            v.itemsize != Py_ssize_t(sizeof(T)) || v.len != Py_ssize_t(sizeof(T))*elements ||
            reinterpret_cast<uintptr_t>(v.buf) % alignof(T)) {
            PyErr_SetString(PyExc_ValueError, "invalid face fit buffer type, alignment or length");
            return nullptr;
        }
        return static_cast<const T *>(v.buf);
    }
};

bool valid(int m, int n) {
    // remap dimensions must fit in signed 16-bit indices. Bound allocation too.
    if (m > 0 && m < 32767 && n > 0 && n <= 8191 && int64_t(m)*n <= 1048576) return true;
    PyErr_SetString(PyExc_ValueError, "invalid face fit dimensions");
    return false;
}

PyObject *project_edges(PyObject *, PyObject *args) {
    PyObject *q0, *r0, *e0, *lw0, *j0, *p0;
    int m, n;
    if (!PyArg_ParseTuple(args, "OOOOOOii", &q0, &r0, &e0, &lw0, &j0, &p0, &m, &n)
        || !valid(m, n)) return nullptr;
    Inputs b;
    auto q = b.read<double>(0, q0, "d", m*4);
    if (!q) return nullptr;
    auto r = b.read<double>(1, r0, "d", m*4);
    if (!r) return nullptr;
    auto e = b.read<double>(2, e0, "d", 8*n);
    if (!e) return nullptr;
    auto lw = b.read<double>(3, lw0, "d", 2);
    if (!lw) return nullptr;
    auto j = b.read<double>(4, j0, "d", 4);
    if (!j) return nullptr;
    auto p = b.read<double>(5, p0, "d", 2);
    if (!p) return nullptr;
    auto result = PyByteArray_FromStringAndSize(nullptr, sizeof(float)*m*8*n);
    if (!result) return nullptr;
    auto dst = reinterpret_cast<float *>(PyByteArray_AS_STRING(result));
    Py_BEGIN_ALLOW_THREADS
    for (int i=0; i<m; ++i, q+=4, r+=4) {
        const double length = lw[0]+q[3], width = lw[1]+q[3];
        for (int k=0; k<8*n; k+=2) {
            const double u = e[k]*length, v = e[k+1]*width;
            const double x = (r[0]*u + r[1]*v) + q[0];
            const double y = (r[2]*u + r[3]*v) + q[1];
            *dst++ = float((j[0]*x + j[1]*y) + p[0]);
            *dst++ = float((j[2]*x + j[3]*y) + p[1]);
        }
    }
    Py_END_ALLOW_THREADS
    return result;
}

PyObject *edge_scores(PyObject *, PyObject *args) {
    PyObject *g0, *normal0;
    int m, n;
    double clip;
    if (!PyArg_ParseTuple(args, "OOiid", &g0, &normal0, &m, &n, &clip)
        || !valid(m, n)) return nullptr;
    if (!(clip > 0 && std::isfinite(clip))) {
        PyErr_SetString(PyExc_ValueError, "invalid gradient clip");
        return nullptr;
    }
    Inputs b;
    auto g = b.read<float>(0, g0, "f", 24*m*n);
    if (!g) return nullptr;
    auto normal = b.read<double>(1, normal0, "d", 8*m);
    if (!normal) return nullptr;
    auto result = PyByteArray_FromStringAndSize(nullptr, sizeof(double)*m*4);
    if (!result) return nullptr;
    auto dst = reinterpret_cast<double *>(PyByteArray_AS_STRING(result));
    Py_BEGIN_ALLOW_THREADS
    for (int i=0; i<4*m; ++i, normal+=2) {
        double sum = 0;
        for (int k=0; k<n; ++k, g+=6) {
            const double x = g[0]*normal[0] + g[3]*normal[1];
            const double y = g[1]*normal[0] + g[4]*normal[1];
            const double z = g[2]*normal[0] + g[5]*normal[1];
            sum += std::min(std::sqrt(x*x+y*y+z*z)/clip, 1.);
        }
        dst[i] = sum/n;
    }
    Py_END_ALLOW_THREADS
    return result;
}

PyMethodDef methods[] = {
    {"project_edges", project_edges, METH_VARARGS, "Project four sampled edges per candidate."},
    {"edge_scores", edge_scores, METH_VARARGS, "Reduce remapped BGR gradients along image normals."},
    {nullptr, nullptr, 0, nullptr}
};
PyModuleDef module = {PyModuleDef_HEAD_INIT, "_fit", nullptr, -1, methods};
}  // namespace

PyMODINIT_FUNC PyInit__fit() { return PyModule_Create(&module); }
