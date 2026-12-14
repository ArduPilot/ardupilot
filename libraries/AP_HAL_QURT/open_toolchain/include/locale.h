#pragma once

// QuRT's C library layout, which differs from Picolibc

#define LC_COLLATE 1
#define LC_CTYPE 2
#define LC_MONETARY 4
#define LC_NUMERIC 8
#define LC_TIME 16
#define LC_MESSAGES 32
#define LC_ALL 63

#ifndef NULL
#define NULL 0
#endif

struct lconv {
    char *currency_symbol;
    char *int_curr_symbol;
    char *mon_decimal_point;
    char *mon_grouping;
    char *mon_thousands_sep;
    char *negative_sign;
    char *positive_sign;
    char frac_digits;
    char n_cs_precedes;
    char n_sep_by_space;
    char n_sign_posn;
    char p_cs_precedes;
    char p_sep_by_space;
    char p_sign_posn;
    char int_frac_digits;
    char int_n_cs_precedes;
    char int_n_sep_by_space;
    char int_n_sign_posn;
    char int_p_cs_precedes;
    char int_p_sep_by_space;
    char int_p_sign_posn;
    char *decimal_point;
    char *grouping;
    char *thousands_sep;
    char *_Frac_grouping;
    char *_Frac_sep;
    char *_False;
    char *_True;
    char *_No;
    char *_Yes;
};

#ifdef __cplusplus
extern "C" {
#endif

struct lconv *localeconv(void);
char *setlocale(int category, const char *locale);

#ifdef __cplusplus
}
#endif
