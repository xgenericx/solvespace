# The names a tool gives what the Property Browser's and the motion window's
# links do: each link function declared in TextWindow and MotionWindow in
# ui.h, as `static void Name(int link, uint32_t v);`, named as it's called
# without Screen, in lower case with dashes, ScreenActivateGroup as
# activate-group; one in the motion window named as one in TextWindow is
# motion-<name>. Written to OUTPUT as `{ &TextWindow::ScreenActivateGroup,
# "activate-group" },`, one a line, for bridgelinks.cpp to include.
#
# cmake -DUI_H=<path to ui.h> -DOUTPUT=<path> -P GenerateLinkNames.cmake
#
# A declaration that looks like a link function's but isn't read as one, as
# one over two lines, stops the build, so that none is left out.

cmake_minimum_required(VERSION 3.18)

if(NOT UI_H OR NOT OUTPUT)
    message(FATAL_ERROR "GenerateLinkNames.cmake: UI_H and OUTPUT are needed")
endif()

# Only the lines that matter: where the classes start and end, and what's
# static in them. A line's own semicolon may split it in two, which none of
# what's matched below depends on.
file(STRINGS "${UI_H}" lines REGEX "^class |^}|static")

set(link_regex
    "^[ \t]*static[ \t]+void[ \t]+([A-Za-z_][A-Za-z0-9_]*)[ \t]*\\([ \t]*int[ \t]*[A-Za-z0-9_]*[ \t]*,[ \t]*uint32_t[ \t]*[A-Za-z0-9_]*[ \t]*\\)")

set(class "")
set(text_functions "")
set(motion_functions "")
set(line_number 0)
foreach(line IN LISTS lines)
    if(line MATCHES "^class[ \t]+(TextWindow|MotionWindow)[ \t:{]")
        set(class "${CMAKE_MATCH_1}")
        continue()
    endif()
    if(line MATCHES "^}")
        set(class "")
        continue()
    endif()
    if(class STREQUAL "")
        continue()
    endif()
    if(line MATCHES "${link_regex}")
        if(class STREQUAL "TextWindow")
            list(APPEND text_functions "${CMAKE_MATCH_1}")
        else()
            list(APPEND motion_functions "${CMAKE_MATCH_1}")
        endif()
    elseif(line MATCHES "static[ \t]+void" AND
           (line MATCHES "uint32_t" OR NOT line MATCHES "\\)"))
        message(FATAL_ERROR "${UI_H}: in ${class}, this looks like a link function's "
                            "declaration, but isn't `static void Name(int link, uint32_t v);` "
                            "on one line, so it can't be named for the bridge:\n${line}")
    endif()
endforeach()

if(NOT text_functions OR NOT motion_functions)
    message(FATAL_ERROR "${UI_H}: no link functions found in TextWindow or MotionWindow")
endif()

function(dashed function out)
    string(REGEX REPLACE "^Screen(.)" "\\1" name "${function}")
    string(REGEX REPLACE "([a-z0-9])([A-Z])" "\\1-\\2" name "${name}")
    string(REGEX REPLACE "([A-Z])([A-Z][a-z])" "\\1-\\2" name "${name}")
    string(TOLOWER "${name}" name)
    set(${out} "${name}" PARENT_SCOPE)
endfunction()

set(names "")
set(text "")
foreach(function IN LISTS text_functions)
    dashed(${function} name)
    if(name IN_LIST names)
        message(FATAL_ERROR "${UI_H}: two of TextWindow's link functions are both named "
                            "${name}; rename one")
    endif()
    list(APPEND names "${name}")
    string(APPEND text "    { &TextWindow::${function}, \"${name}\" },\n")
endforeach()
set(text_names "${names}")
foreach(function IN LISTS motion_functions)
    dashed(${function} name)
    if(name IN_LIST text_names)
        set(name "motion-${name}")
    endif()
    if(name IN_LIST names)
        message(FATAL_ERROR "${UI_H}: two link functions are both named ${name}; rename one")
    endif()
    list(APPEND names "${name}")
    string(APPEND text "    { &MotionWindow::${function}, \"${name}\" },\n")
endforeach()

file(WRITE "${OUTPUT}" "${text}")
