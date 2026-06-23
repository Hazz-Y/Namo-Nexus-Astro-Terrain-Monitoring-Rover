#ifndef MAPFLOAT_H
#define MAPFLOAT_H

/**
 * Helper function to map float values from one range to another.
 * Built-in Arduino map() function only supports integer math, so this
 * utility is required for high-precision motor mapping.
 */
inline float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

#endif // MAPFLOAT_H
