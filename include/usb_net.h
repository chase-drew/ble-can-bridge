#ifndef USB_NET_H
#define USB_NET_H

// =============================================================================
// USB management network (CDC-NCM device mode)
// =============================================================================
// With no KORLAN on the port, the Nano becomes a driverless USB Ethernet
// adapter: the computer gets an address by DHCP and reaches the normal web UI
// at http://USBNET_IP/. No gateway and no DNS are offered, so the computer's
// own internet/default route is left alone.
// =============================================================================

// Start the NCM device + netif + DHCP server. Call only after usb8dev.end()
// has released the OTG controller and PHY.
bool usbNetBegin();

// True once usbNetBegin() succeeded (stays true until reboot).
bool usbNetActive();

#endif // USB_NET_H
