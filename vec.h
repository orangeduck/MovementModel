#pragma once

#include "common.h"

struct vec2
{
    vec2() : x(0.0f), y(0.0f) {}
    vec2(float _x, float _y) : x(_x), y(_y) {}
    
    float x, y;
};

static inline vec2 operator+(float s, vec2 v)
{
    return vec2(v.x + s, v.y + s);
}

static inline vec2 operator+(vec2 v, float s)
{
    return vec2(v.x + s, v.y + s);
}

static inline vec2 operator+(vec2 v, vec2 w)
{
    return vec2(v.x + w.x, v.y + w.y);
}

static inline vec2 operator-(float s, vec2 v)
{
    return vec2(v.x - s, v.y - s);
}

static inline vec2 operator-(vec2 v, float s)
{
    return vec2(v.x - s, v.y - s);
}

static inline vec2 operator-(vec2 v, vec2 w)
{
    return vec2(v.x - w.x, v.y - w.y);
}

static inline vec2 operator*(float s, vec2 v)
{
    return vec2(v.x * s, v.y * s);
}

static inline vec2 operator*(vec2 v, float s)
{
    return vec2(v.x * s, v.y * s);
}

static inline vec2 operator*(vec2 v, vec2 w)
{
    return vec2(v.x * w.x, v.y * w.y);
}

static inline vec2 operator/(vec2 v, float s)
{
    return vec2(v.x / s, v.y / s);
}

static inline vec2 operator/(float s, vec2 v)
{
    return vec2(s / v.x, s / v.y);
}

static inline vec2 operator/(vec2 v, vec2 w)
{
    return vec2(v.x / w.x, v.y / w.y);
}

static inline vec2 operator-(vec2 v)
{
    return vec2(-v.x, -v.y);
}

static inline float dot(vec2 v, vec2 w)
{
    return v.x*w.x + v.y*w.y;
}

static inline float length(vec2 v)
{
    return sqrtf(v.x*v.x + v.y*v.y);
}

static inline vec2 normalize(vec2 v, float eps=1e-8f)
{
    return v / (length(v) + eps);
}

static inline vec2 lerp(vec2 v, vec2 w, float alpha)
{
    return v * (1.0f - alpha) + w * alpha;
}

static inline vec2 rotate(float angle, vec2 v)
{
    return vec2(
        v.x * cosf(-angle) - v.y * sinf(-angle),
        v.x * sinf(-angle) + v.y * cosf(-angle));
}

static inline vec2 unrotate(float angle, vec2 v)
{
    return rotate(-angle, v);
}