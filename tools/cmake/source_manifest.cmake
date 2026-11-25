# source_manifest.cmake - write the source manifest of a built program (decision H-T4).
#
# Run after each link of a program (POST_BUILD), as:
#   cmake -DREPO_ROOT=<repo> -DSRC_ROOT=<repo>/src -DSEEDS="<a.cpp>|<b.cpp>|..." -DOUT=<program>.sources -P this
#
# SEEDS are the program's own .cpp files and those of the project libraries it links. Every
# `#include "..."` they contain is followed, recursively (resolved next to the including file,
# then under SRC_ROOT); angle-bracket includes (the standard library, GoogleTest) are not project
# sources and are skipped. Conditional includes are followed too, so the set can only be larger
# than what was compiled, never smaller. A header generated at configure time is represented by
# its template (src/<path>.in). A quoted include that resolves nowhere stops the build.
#
# Output: one line per file, sorted by path, "<sha256>  <path relative to REPO_ROOT, with />". The Python
# test harness re-hashes the same files and fails, naming them, if any differ: a program that was
# not rebuilt after a source change is caught by content, whatever the file timestamps say.

cmake_minimum_required(VERSION 3.25)  # policies for script mode (IN_LIST, POP_FRONT)

if(NOT REPO_ROOT OR NOT SRC_ROOT OR NOT SEEDS OR NOT OUT)
  message(FATAL_ERROR "source_manifest.cmake needs REPO_ROOT, SRC_ROOT, SEEDS and OUT")
endif()

string(REPLACE "|" ";" queue "${SEEDS}")
set(seen "")
set(unresolved "")
while(queue)
  list(POP_FRONT queue src)
  get_filename_component(src "${src}" ABSOLUTE)
  if(src IN_LIST seen)
    continue()
  endif()
  if(NOT EXISTS "${src}")
    message(FATAL_ERROR "source_manifest.cmake: ${src} does not exist")
  endif()
  list(APPEND seen "${src}")
  file(STRINGS "${src}" lines REGEX "^[ \t]*#[ \t]*include[ \t]*\"")
  get_filename_component(dir "${src}" DIRECTORY)
  foreach(line IN LISTS lines)
    string(REGEX REPLACE "^[ \t]*#[ \t]*include[ \t]*\"([^\"]+)\".*$" "\\1" inc "${line}")
    if(EXISTS "${dir}/${inc}")
      list(APPEND queue "${dir}/${inc}")
    elseif(EXISTS "${SRC_ROOT}/${inc}")
      list(APPEND queue "${SRC_ROOT}/${inc}")
    elseif(EXISTS "${SRC_ROOT}/${inc}.in")
      # A header CMake generates at configure time (sim/build_info.hpp): its template is the
      # source. The values filled in (version, git commit) are build metadata, not code.
      list(APPEND queue "${SRC_ROOT}/${inc}.in")
    else()
      list(APPEND unresolved "${inc} (from ${src})")
    endif()
  endforeach()
endwhile()

if(unresolved)
  # A quoted include that is not a project file would leave a dependency unchecked: refuse.
  list(JOIN unresolved "\n  " text)
  message(FATAL_ERROR "source_manifest.cmake: unresolved quoted includes:\n  ${text}")
endif()

set(rels "")
foreach(src IN LISTS seen)
  file(RELATIVE_PATH rel "${REPO_ROOT}" "${src}")
  list(APPEND rels "${rel}")
endforeach()
list(SORT rels COMPARE STRING)  # sorted by path
set(entries "")
foreach(rel IN LISTS rels)
  file(SHA256 "${REPO_ROOT}/${rel}" hash)
  list(APPEND entries "${hash}  ${rel}")
endforeach()
list(JOIN entries "\n" body)
file(WRITE "${OUT}" "${body}\n")
