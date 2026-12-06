#ifndef __HELPERS_H__
#define __HELPERS_H__

#define BITFIELD(NAME, VALUE) (((VALUE) << _## NAME ##_POSITION) & _ ## NAME ## _MASK)

#endif /*__HELPERS_H__*/