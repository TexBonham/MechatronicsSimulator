#import <stdio.h>
#embed <stdio.h>
#include_next <stdint.h>
??=include <stdio.h>
static const char trigraph[] = "??/" /*"; // */
#define MARK ??' '"' "/*" // */
#if __has_include(<none/*none>) // */
#elif __has_include("a\") && __has_include("/*") // */
#endif
#pragma GCC system_header
_Pragma("GCC system_header")
#define SILENCE(text) _Pragma(#text)
