// Per-band kernels. Inputs remain pinned and read-only until the GIL is restored.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace {
using Pixel = uint16_t;
struct Buffers {
    Py_buffer views[3]{};
    ~Buffers() { for (auto &v : views) if (v.obj) PyBuffer_Release(&v); }
    const Pixel *read(int i, PyObject *obj, int size) {
        auto &v = views[i];
        if (PyObject_GetBuffer(obj, &v, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT)) return nullptr;
        if (v.itemsize != 2 || v.len != 2*size || !v.format || strcmp(v.format,"H") ||
            reinterpret_cast<uintptr_t>(v.buf) % alignof(Pixel)) {
            PyErr_SetString(PyExc_ValueError, "expected contiguous native uint16 buffer of matching size");
            return nullptr;
        }
        return static_cast<const Pixel *>(v.buf);
    }
};
bool valid(int h, int w) {
    if (h > 0 && w > 0 && int64_t(h)*w <= 16777216) return true;
    PyErr_SetString(PyExc_ValueError, "invalid spatial image geometry");
    return false;
}
PyObject *clean(PyObject *, PyObject *args) {
    PyObject *raw, *table, *limits;
    int h,w;
    if (!PyArg_ParseTuple(args,"OOOii",&raw,&table,&limits,&h,&w) || !valid(h,w)) return nullptr;
    Buffers buf;
    const int n=h*w;
    auto src=buf.read(0,raw,n);
    if (!src) return nullptr;
    auto lut=buf.read(1,table,65536);
    if (!lut) return nullptr;
    auto threshold=buf.read(2,limits,65536);
    if (!threshold) return nullptr;
    auto result=PyByteArray_FromStringAndSize(nullptr,2*n);
    if (!result) return nullptr;
    auto dst=reinterpret_cast<Pixel *>(PyByteArray_AS_STRING(result));
    int removed=0;
    Py_BEGIN_ALLOW_THREADS
    for (int i=0;i<n;++i) dst[i]=lut[src[i]];
    // Read neighbours through the LUT, never from the partially cleaned destination.
    for (int y=1;y<h-1;++y) for (int i=y*w+1;i<(y+1)*w-1;++i) {
        int z=dst[i];
        if (!z) continue;
        const int t=threshold[z];
        auto far=[&](int j) {
            int a=lut[src[j]];
            return a>t && std::abs(z-a)>t;
        };
        if ((far(i-1)&&far(i+1)) || (far(i-w)&&far(i+w))) {
            dst[i]=0;
            ++removed;
        }
    }
    Py_END_ALLOW_THREADS
    return Py_BuildValue("Ni",result,removed);
}
PyObject *fill(PyObject *, PyObject *args) {
    PyObject *image;
    int h,w,k,range;
    double fraction;
    if (!PyArg_ParseTuple(args,"Oiiidi",&image,&h,&w,&k,&fraction,&range) || !valid(h,w)) return nullptr;
    if ((k!=3 && k!=5) || !(fraction>0 && fraction<=1) || range<0) {
        PyErr_SetString(PyExc_ValueError,"invalid hole filter parameters");
        return nullptr;
    }
    Buffers buf;
    auto src=buf.read(0,image,h*w);
    if (!src) return nullptr;
    auto result=PyByteArray_FromStringAndSize(nullptr,2*h*w);
    if (!result) return nullptr;
    auto dst=reinterpret_cast<Pixel *>(PyByteArray_AS_STRING(result));
    const int r=k/2;
    const float required=float(fraction*k*k);
    int filled=0;
    Py_BEGIN_ALLOW_THREADS
    std::memcpy(dst,src,2*h*w);
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
        if (src[y*w+x]) continue;
        int count=0,sum=0,lo=65535,hi=0;
        for (int j=std::max(0,y-r);j<=std::min(h-1,y+r) && hi-lo<range;++j)
            for (int i=std::max(0,x-r);i<=std::min(w-1,x+r);++i) {
                int z=src[j*w+i];
                if (!z) continue;
                ++count;
                sum+=z;
                lo=std::min(lo,z);
                hi=std::max(hi,z);
            }
        if (count && count>=required && hi-lo<range) {
            dst[y*w+x]=Pixel(std::nearbyint(float(sum)/count));
            ++filled;
        }
    }
    Py_END_ALLOW_THREADS
    return Py_BuildValue("Ni",result,filled);
}
PyMethodDef methods[]={{"clean",clean,METH_VARARGS,"LUT and flying pixel rejection"},
                       {"fill",fill,METH_VARARGS,"Fill eligible holes"},{}};
PyModuleDef module={PyModuleDef_HEAD_INIT,"_spatial",nullptr,-1,methods};
}
PyMODINIT_FUNC PyInit__spatial(){ return PyModule_Create(&module); }
