# Host testbed for the kb-esb protocol core (no Zephyr, no radio).
#
#   cmake -S extra-modules/kb-esb/tests/host -B build/kb-esb-tests
#   cmake --build build/kb-esb-tests && ctest --test-dir build/kb-esb-tests --output-on-failure
#
# The same proto.c / periph_core.c / central_core.c that go into the firmware
# are compiled here with sanitizers and driven over a simulated radio channel.
cmake_minimum_required(VERSION 3.16)
project(kb_esb_host_tests C)

set(CMAKE_C_STANDARD 11)
set(MODULE ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(CORE ${MODULE}/src/proto.c ${MODULE}/src/periph_core.c ${MODULE}/src/central_core.c)

add_compile_options(-Wall -Wextra -Werror -Wno-unused-parameter -g -O1
                    -fsanitize=address,undefined -fno-sanitize-recover=all)
add_link_options(-fsanitize=address,undefined)
include_directories(${MODULE}/include)

enable_testing()

add_executable(test_proto test_proto.c ${CORE})
add_test(NAME proto COMMAND test_proto)

add_executable(test_link test_link.c ${CORE})
add_test(NAME link COMMAND test_link)

add_executable(sim sim.c ${CORE})
target_link_libraries(sim m)
# Every scenario, several seeds each. `sim --help` lists them.
add_test(NAME sim COMMAND sim --seeds 8)
