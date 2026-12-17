# check_hosted_independence.awk
# Usage: awk -f check_hosted_independence.awk files...
# Prints preprocessor conditionals that test UNIT_TEST, ENABLE_SIMULATOR,
# SIMULATOR_BUILD or SITL, and HOSTED_BUILD outside the build configuration
# headers. Continued lines are joined and comments ignored.
# src/main/build/build_config.h keeps its #ifdef UNIT_TEST for STATIC_UNIT_TESTED.

BEGIN {
    hosted["src/main/platform.h"] = 1
    hosted["src/main/target/common_pre.h"] = 1
    hosted["src/main/target/common_post.h"] = 1
    hosted["src/main/common/utils.h"] = 1
    hosted["src/main/blackbox/blackbox_virtual.h"] = 1
}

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
    if (code ~ /[^A-Za-z0-9_](UNIT_TEST|ENABLE_SIMULATOR|SIMULATOR_BUILD|SITL)([^A-Za-z0-9_]|$)/) {
        if (FILENAME == "src/main/build/build_config.h" && code ~ /^[ \t]*#[ \t]*ifdef[ \t]+UNIT_TEST[ \t]*$/) next
    } else if (code !~ /[^A-Za-z0-9_]HOSTED_BUILD([^A-Za-z0-9_]|$)/ || (FILENAME in hosted)) {
        next
    }
    print FILENAME ":" start ": " text
}
