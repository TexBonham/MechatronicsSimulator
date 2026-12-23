/* #include <stdio.h>
#include <stdlib.h> */
// #include <math.h>
#include <stdint.h> /* over
#include <string.h> */
#include "good_local.h" // #include <time.h>
#/**/include <stddef.h>
static const char text[] = "#include <stdio.h>";
static const char spliced[] = "\
#include <stdio.h>";
static const char closer[] = "/*"; /* "*/ int32_t include;
#define include_text "/* \" */"
/* #import <stdio.h>, ??=include <stdio.h>, ??/ and #pragma GCC system_header */
static const char pragma[] = "_Pragma(\"GCC system_header\") #embed <stdio.h> ??";
#pragma GCC diagnostic push
_Pragma("GCC diagnostic pop")
#if defined(__has_include) && __has_include(<stdint.h>) /* it is there */
#endif
