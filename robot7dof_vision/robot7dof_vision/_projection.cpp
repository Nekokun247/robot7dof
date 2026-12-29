// Fused registration for DepthRegistrarFast. No NumPy ABI dependency.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {
struct Inputs {
    Py_buffer views[8]{};
    ~Inputs() { for (auto &v : views) if (v.obj) PyBuffer_Release(&v); }
    bool read(int i, PyObject *obj, const char *fmt, Py_ssize_t length) {
        auto &v = views[i];
        if (PyObject_GetBuffer(obj, &v, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT)) return false;
        const int bytes = i ? sizeof(float) : sizeof(uint16_t);
        if (!v.format || strcmp(v.format, fmt) || v.itemsize != bytes ||
            v.len % bytes || (length >= 0 && v.len / bytes != length) ||
            reinterpret_cast<uintptr_t>(v.buf) % bytes) {
            PyErr_SetString(PyExc_ValueError, "invalid projection array format, alignment or size");
            return false;
        }
        return true;
    }
    const float *f(int i) const { return static_cast<const float *>(views[i].buf); }
};

PyObject *project(PyObject *, PyObject *args) {
    PyObject *a[8], *edges;
    int width, height, corrected;
    float shift;
    if (!PyArg_ParseTuple(args, "OOOOOOOOOiifp", &a[0], &a[1], &a[2], &a[3],
                          &a[4], &a[5], &a[6], &a[7], &edges, &width, &height,
                          &shift, &corrected)) return nullptr;
    Inputs in;
    if (!in.read(0, a[0], "H", -1)) return nullptr;
    const Py_ssize_t n = in.views[0].len / 2;
    const int64_t pixels = int64_t(width) * height;
    if (width <= 0 || height <= 0 || pixels > 16777216 || n <= 0 || n > 16777216 ||
        !PyTuple_Check(edges) || !PyTuple_GET_SIZE(edges) || PyTuple_GET_SIZE(edges) > 256) {
        PyErr_SetString(PyExc_ValueError, "invalid image geometry or bands");
        return nullptr;
    }
    for (int i = 1; i < 8; ++i) {
        if (i == 7 && a[i] == Py_None) continue;
        if (!in.read(i, a[i], "f", i == 1 ? 65536 : n)) return nullptr;
    }
    Py_ssize_t ends[256], bands = PyTuple_GET_SIZE(edges);
    for (int b = 0; b < bands; ++b) {
        ends[b] = PyLong_AsSsize_t(PyTuple_GET_ITEM(edges, b));
        if (PyErr_Occurred()) return nullptr;
        if (ends[b] < (b ? ends[b-1] : 0) || ends[b] > n || (b == bands-1 && ends[b] != n)) {
            PyErr_SetString(PyExc_ValueError, "invalid band boundary");
            return nullptr;
        }
    }
    const auto *z = static_cast<const uint16_t *>(in.views[0].buf);
    const auto *lut = in.f(1), *ku = in.f(2), *kv = in.f(3), *u0 = in.f(4),
               *v0 = in.f(5), *cz = in.f(6), *bias = in.f(7);
    std::vector<uint16_t> band, depth;
    std::vector<int> index;
    try {
        band.resize(pixels);
        depth.resize(n);
        index.resize(n);
    } catch (const std::bad_alloc &) { return PyErr_NoMemory(); }
    PyObject *result = PyByteArray_FromStringAndSize(nullptr, pixels * 2);
    if (!result) return nullptr;
    auto *out = reinterpret_cast<uint16_t *>(PyByteArray_AS_STRING(result));
    Py_BEGIN_ALLOW_THREADS
    std::fill_n(out, pixels, 0);
    Py_ssize_t start = 0;
    for (int b = 0; b < bands; ++b) {
        // Match NumPy advanced indexing: last write, then last candidate
        // strictly nearer than that original write (not a full z-buffer).
        for (auto i = start; i < ends[b]; ++i) {
            index[i] = -1;
            if (!z[i] || z[i] == 65535) continue;
            float w = lut[z[i]];
            if (bias) w -= bias[i];
            if (corrected || bias) w = std::max(w, 1e-6f);
            float u = ku[i]*w + u0[i], v = kv[i]*w + v0[i];
            if (!(u >= 0 && u < width && v >= 0 && v < height)) continue;
            float value = ((corrected || bias) ? 1.f/w : float(z[i])) * cz[i] + shift;
            // Reject invalid rounded millimetres before narrowing to uint16.
            if (!(value >= 1.f && value < 65535.f)) continue;
            int p = int(v)*width + int(u);
            index[i] = p;
            band[p] = depth[i] = uint16_t(int32_t(value));
        }
        // Process reverse order, merge once per occupied pixel after selection.
        for (auto i = ends[b]; i-- > start;) {
            int p = index[i];
            if (p < 0 || depth[i] >= band[p]) continue;
            auto d = depth[i];
            if (d && (!out[p] || d < out[p])) out[p] = d;
            band[p] = 0;
        }
        for (auto i = start; i < ends[b]; ++i) {
            int p = index[i];
            if (p < 0 || !band[p]) continue;
            if (!out[p] || band[p] < out[p]) out[p] = band[p];
            band[p] = 0;
        }
        start = ends[b];
    }
    for (int64_t p = 0; p < pixels; ++p) if (out[p] == 65535) out[p] = 0;
    Py_END_ALLOW_THREADS
    return result;
}
PyMethodDef methods[] = {{"project", project, METH_VARARGS, "Project calibrated uint16 depth."}, {}};
PyModuleDef module = {PyModuleDef_HEAD_INIT, "_projection", nullptr, -1, methods};
}
PyMODINIT_FUNC PyInit__projection() { return PyModule_Create(&module); }
