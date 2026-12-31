// Per-band kernels. Inputs remain pinned and read-only until the GIL is restored.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace {
using Pixel = uint16_t;
struct Buffers {
    Py_buffer views[4]{};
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
PyObject *fill_impl(PyObject *args, bool masked) {
    PyObject *image, *candidates=nullptr;
    int h,w,k,range;
    double fraction;
    if (!PyArg_ParseTuple(args,masked ? "OiiidiO" : "Oiiidi",&image,&h,&w,&k,&fraction,&range,&candidates)
        || !valid(h,w)) return nullptr;
    if ((k!=3 && k!=5) || !(fraction>0 && fraction<=1) || range<0) {
        PyErr_SetString(PyExc_ValueError,"invalid hole filter parameters");
        return nullptr;
    }
    Buffers buf;
    auto src=buf.read(0,image,h*w);
    if (!src) return nullptr;
    const uint8_t *eligible=nullptr;
    if (candidates) {
        auto &v=buf.views[1];
        if (PyObject_GetBuffer(candidates,&v,PyBUF_C_CONTIGUOUS | PyBUF_FORMAT)) return nullptr;
        if (v.itemsize!=1 || v.len!=h*w || !v.format || strcmp(v.format,"B")) {
            PyErr_SetString(PyExc_ValueError,"expected uint8 candidate mask of matching size");
            return nullptr;
        }
        eligible=static_cast<const uint8_t *>(v.buf);
    }
    auto result=PyByteArray_FromStringAndSize(nullptr,2*h*w);
    if (!result) return nullptr;
    auto dst=reinterpret_cast<Pixel *>(PyByteArray_AS_STRING(result));
    const int r=k/2;
    const float required=float(fraction*k*k);
    int filled=0;
    Py_BEGIN_ALLOW_THREADS
    std::memcpy(dst,src,2*h*w);
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
        if ((eligible && !eligible[y*w+x]) || src[y*w+x]) continue;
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
PyObject *fill(PyObject *, PyObject *args) { return fill_impl(args, false); }
PyObject *fill_candidates(PyObject *, PyObject *args) { return fill_impl(args, true); }
// Zero becomes UINT16_MAX before the reduction. An all-hole block
// wraps back to zero. Discard an unmatched bottom row or right column.
PyObject *min2(PyObject *, PyObject *args) {
    PyObject *image;
    int h,w;
    if (!PyArg_ParseTuple(args,"Oii",&image,&h,&w) || !valid(h,w)) return nullptr;
    Buffers buf;
    auto src=buf.read(0,image,h*w);
    if (!src) return nullptr;
    auto result=PyByteArray_FromStringAndSize(nullptr,2*(h/2)*(w/2));
    if (!result) return nullptr;
    auto dst=reinterpret_cast<Pixel *>(PyByteArray_AS_STRING(result));
    Py_BEGIN_ALLOW_THREADS
    for (int y=0;y<h/2;++y) {
        auto top=src+2*y*w;
        auto bottom=top+w;
        int x=0;
#if defined(__SSE2__)
        // Signed min after adding 32767 orders uint16 as 1..65535,0.
        // Reduce two rows, then adjacent columns. Keep the low signed
        // half of each 32-bit lane before packing eight output pixels.
        const auto bias=_mm_set1_epi16(32767);
        auto reduce4=[&](int i) {
            auto a=_mm_loadu_si128(reinterpret_cast<const __m128i *>(top+i));
            auto b=_mm_loadu_si128(reinterpret_cast<const __m128i *>(bottom+i));
            auto v=_mm_min_epi16(_mm_add_epi16(a,bias),_mm_add_epi16(b,bias));
            auto m=_mm_min_epi16(v,_mm_srli_epi32(v,16));
            return _mm_srai_epi32(_mm_slli_epi32(m,16),16);
        };
        for (;x+8<=w/2;x+=8) {
            auto v=_mm_packs_epi32(reduce4(2*x),reduce4(2*x+8));
            _mm_storeu_si128(reinterpret_cast<__m128i *>(dst+y*(w/2)+x),_mm_sub_epi16(v,bias));
        }
#endif
        for (;x<w/2;++x) {
            int i=2*x;
            auto a=std::min(Pixel(top[i]-1),Pixel(top[i+1]-1));
            auto b=std::min(Pixel(bottom[i]-1),Pixel(bottom[i+1]-1));
            dst[y*(w/2)+x]=Pixel(std::min(a,b)+1);
        }
    }
    Py_END_ALLOW_THREADS
    return result;
}
// OpenCV computes the weighted image, preserving its rounding path.
// Fold the previous per-pixel comparisons, masks and age update into one pass.
PyObject *temporal(PyObject *, PyObject *args) {
    PyObject *objects[4];
    int h,w,persist;
    float delta;
    if (!PyArg_ParseTuple(args,"OOOOiifi",&objects[0],&objects[1],&objects[2],&objects[3],
                          &h,&w,&delta,&persist) || !valid(h,w)) return nullptr;
    Buffers buffers;
    const int n=h*w;
    for (int i=0;i<4;++i) {
        auto &v=buffers.views[i];
        if (PyObject_GetBuffer(objects[i],&v,PyBUF_C_CONTIGUOUS | PyBUF_FORMAT)) return nullptr;
        const int size=i==3 ? 1 : sizeof(float);
        if (v.itemsize!=size || v.len!=size*n || !v.format || strcmp(v.format,i==3 ? "B":"f") ||
            (i!=3 && reinterpret_cast<uintptr_t>(v.buf)%alignof(float))) {
            PyErr_SetString(PyExc_ValueError,"invalid temporal buffer format, alignment or size");
            return nullptr;
        }
    }
    auto x=static_cast<const float *>(buffers.views[0].buf);
    auto prev=static_cast<const float *>(buffers.views[1].buf);
    auto blend=static_cast<const float *>(buffers.views[2].buf);
    auto age=static_cast<const uint8_t *>(buffers.views[3].buf);
    auto result=PyByteArray_FromStringAndSize(nullptr,5*n);
    if (!result) return nullptr;
    auto out=reinterpret_cast<float *>(PyByteArray_AS_STRING(result));
    auto next_age=reinterpret_cast<uint8_t *>(PyByteArray_AS_STRING(result)+4*n);
    Py_BEGIN_ALLOW_THREADS
    for (int i=0;i<n;++i) {
        if (x[i]>0) {
            out[i]=prev[i]>0 && std::abs(x[i]-prev[i])<=delta ? blend[i] : x[i];
            next_age[i]=0;
        } else {
            out[i]=prev[i]>0 && age[i]<persist ? prev[i] : x[i];
            next_age[i]=uint8_t(std::min(255,int(age[i])+1));
        }
    }
    Py_END_ALLOW_THREADS
    return result;
}
PyMethodDef methods[]={{"temporal",temporal,METH_VARARGS,"Temporal selection and age"},
                       {"min2",min2,METH_VARARGS,"Nearest nonzero depth per 2x2 block"},
                       {"clean",clean,METH_VARARGS,"LUT and flying pixel rejection"},
                       {"fill_candidates",fill_candidates,METH_VARARGS,"Check preselected holes"},
                       {"fill",fill,METH_VARARGS,"Fill eligible holes"},{}};
PyModuleDef module={PyModuleDef_HEAD_INIT,"_spatial",nullptr,-1,methods};
}
PyMODINIT_FUNC PyInit__spatial(){ return PyModule_Create(&module); }
