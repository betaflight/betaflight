# check_hosted_independence.awk
# Usage: awk -f check_hosted_independence.awk files...
# Prints preprocessor conditionals that test UNIT_TEST, ENABLE_SIMULATOR,
# SIMULATOR_BUILD or SITL. Continued lines are joined and comments ignored.
# build/build_config.h keeps its #ifdef UNIT_TEST for STATIC_UNIT_TESTED.

FNR == 1 { buf = ""; incomment = 0 }

{
    if (buf == "") start = FNR
    line = $0
    cont = sub(/\\$/, "", line)
    buf = buf line
    if (cont) next

    code = ""
    rest = buf
    while (rest != "") {
        if (incomment) {
            i = index(rest, "*/")
            if (i) {
                rest = substr(rest, i + 2)
                code = code " "
                incomment = 0
            } else {
                rest = ""
            }
        } else {
            i = index(rest, "/*")
            j = index(rest, "//")
            if (j && (!i || j < i)) {
                code = code substr(rest, 1, j - 1)
                rest = ""
            } else if (i) {
                code = code substr(rest, 1, i - 1)
                rest = substr(rest, i + 2)
                incomment = 1
            } else {
                code = code rest
                rest = ""
            }
        }
    }
    text = buf
    buf = ""

    if (code !~ /^[ \t]*#[ \t]*(if|ifdef|ifndef|elif)[^A-Za-z0-9_]/) next
    if (code !~ /[^A-Za-z0-9_](UNIT_TEST|ENABLE_SIMULATOR|SIMULATOR_BUILD|SITL)([^A-Za-z0-9_]|$)/) next
    if (FILENAME ~ /(^|\/)build\/build_config\.h$/ && code ~ /^[ \t]*#[ \t]*ifdef[ \t]+UNIT_TEST[ \t]*$/) next
    print FILENAME ":" start ": " text
}
