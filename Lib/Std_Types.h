#ifndef STD_TYPES_H
#define STD_TYPES_H

#include <stdint.h>

typedef uint8_t   uint8;
typedef uint16_t  uint16;
typedef uint32_t  uint32;
typedef int8_t    sint8;
typedef int16_t   sint16;
typedef int32_t   sint32;
typedef float     float32;
typedef double    float64;

// Boolean type
typedef uint8_t   boolean;
#define TRUE      ((boolean)1u)
#define FALSE     ((boolean)0u)



#endif /* STD_TYPES_H */
