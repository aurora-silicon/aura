#include <stdlib.h>
#define memalign(a, s) aligned_alloc((a), (((s) + (a) - 1) / (a)) * (a))
