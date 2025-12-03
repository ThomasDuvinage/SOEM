add_executable(rft_ec02_server rft_ec02_server.c)
target_link_libraries(rft_ec02_server soem)
install(TARGETS rft_ec02_server DESTINATION bin)
