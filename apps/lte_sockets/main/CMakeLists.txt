set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# main.c is the example; at its end the lab's USB console (SIM upload by scripts/load_sim.py, `version`): a product
# loads its SIM with lte_netif_set_sim from its own storage and needs neither it nor sdr_os.
idf_component_register(SRCS "main.c" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES lte_netif esp_netif esp_event lwip sdr_os esp_timer)

set(stamped main.c)
include(${repo}/apps/build_stamp.cmake)
