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
