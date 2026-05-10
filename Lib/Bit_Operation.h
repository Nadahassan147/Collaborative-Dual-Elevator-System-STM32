//
// Created by nayer on 4/14/2026.
//

#ifndef BIT_OPERATION_H
#define BIT_OPERATION_H

#define SET_BIT(r, bit)           ((r) |=  (1u << (bit)))
#define CLR_BIT(r, bit)           ((r) &= ~(1u << (bit)))
#define TOG_BIT(r, bit)        ((r) ^= (1u << (bit)))
#define GET_BIT(r, bit)           (((r) >> (bit)) & 1u)


#define SET_FIELD(r, pos, width, v) ((r) = (((r) & ~(((1u << (width)) - 1u) << (pos))) | ( ((v) &  ((1u << (width)) - 1u)) << (pos))) )

#define GET_FIELD(r, pos, width) (((r) >> (pos)) & ((1u << (width)) - 1u))



#endif