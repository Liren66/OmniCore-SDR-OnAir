// GCC 11 (Ubuntu 22.04) has no __builtin_shufflevector. CMakeLists.txt puts this header in front of every C++ file there, and nowhere else.
#pragma once

#ifdef __cplusplus
namespace dect2 {
template <int Bytes> struct ShuffleIndex;
template <> struct ShuffleIndex<1> { typedef signed char type; };
template <> struct ShuffleIndex<2> { typedef short type; };
template <> struct ShuffleIndex<4> { typedef int type; };
template <> struct ShuffleIndex<8> { typedef long long type; };

template <class T> struct ShuffleBare { typedef T type; };
template <class T> struct ShuffleBare<T&> { typedef T type; };
template <class T> struct ShuffleBare<const T&> { typedef T type; };

template <int... I, class A, class B>
inline __attribute__((always_inline)) auto shuffleVector(const A& a, const B& b) {
    typedef typename ShuffleBare<decltype(a[0])>::type E;
    constexpr int kFrom = sizeof(A) / sizeof(E), kTo = sizeof...(I);
    typedef E Out __attribute__((vector_size(sizeof(E) * kTo)));
    if constexpr (kFrom == kTo && sizeof(A) == sizeof(B)) {
        typedef typename ShuffleIndex<sizeof(E)>::type N;
        typedef N Index __attribute__((vector_size(sizeof(E) * kTo)));
        return static_cast<Out>(__builtin_shuffle(a, b, Index{static_cast<N>(I < 0 ? 0 : I)...}));
    } else {
        return Out{(I < 0 ? E(0) : I < kFrom ? a[I < 0 || I >= kFrom ? 0 : I] : b[I < kFrom ? 0 : I - kFrom])...};
    }
}
}
#define __builtin_shufflevector(a, b, ...) ::dect2::shuffleVector<__VA_ARGS__>(a, b)
#endif
