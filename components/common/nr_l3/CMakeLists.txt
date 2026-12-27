# nr_l3: 5G above the physical layer: keys, RRC, NAS, the link (MAC, RLC, PDCP), and on them the phone (nr_ue.h) and the cell (nr_core.h).
# Each app links only its side: nr_ue.c wants the soft SIM of components/modem/lte_ue, nr_core.c the 4G cell's core (components/tower/core).
set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(uicc ${repo}/third_party/onomondo-uicc)
idf_component_register(SRCS "nr_sec.c" "nr_rrc.c" "nr_nas.c" "nr_link.c" "nr_ue.c" "nr_core.c" "nr_call.c"
                       INCLUDE_DIRS "include" "${repo}/components/modem/lte_ue" "${repo}/components/tower/core"
                       PRIV_INCLUDE_DIRS "${repo}/components/common/lte_phy" "${uicc}/include" "${uicc}/src/softsim"
                       REQUIRES lte_sec nr)
