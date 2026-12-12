set(tiny USER/Component/TinyUSB/src)
set(lw USER/Component/lwIP/src)
target_sources(${PROJECT_NAME} PRIVATE
    USER/BSP/usb/usb_ecm.c
    USER/BSP/usb/usb_descriptors.c
    USER/Component/network/mcu_udp.c
    USER/Component/network/network_transport.c
    USER/APP/network/app_network.c
    USER/Component/TinyUSB/lib/networking/rndis_reports.c
    ${tiny}/tusb.c
    ${tiny}/common/tusb_fifo.c
    ${tiny}/device/usbd.c
    ${tiny}/class/net/ecm_rndis_device.c
    ${tiny}/portable/synopsys/dwc2/dcd_dwc2.c
    ${tiny}/portable/synopsys/dwc2/dwc2_common.c
    ${lw}/netif/ethernet.c
)
foreach(unit init def inet_chksum ip mem memp netif pbuf stats sys timeouts udp
             ipv4/etharp ipv4/icmp ipv4/ip4 ipv4/ip4_addr)
    target_sources(${PROJECT_NAME} PRIVATE ${lw}/core/${unit}.c)
endforeach()
target_include_directories(${PROJECT_NAME} PRIVATE
    USER/APP/network USER/BSP/usb USER/Component/network
)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
    ${tiny} ${lw}/include USER/Component/TinyUSB/lib/networking
)
target_compile_definitions(${PROJECT_NAME} PRIVATE G4_NETWORK)
