/* ---------------------------------------------------------------
 * font8x8.c - holds the 8x8 bitmap font data.
 *
 * The font file (third_party/font8x8, public domain, by Daniel Hepper)
 * stores bytes like 0xFF in a 'char'. C allows that, C++ does not, so
 * we compile the data here as C. ui.cpp reaches it with 'extern "C"'.
 * --------------------------------------------------------------- */
#include "font8x8/font8x8_basic.h"
