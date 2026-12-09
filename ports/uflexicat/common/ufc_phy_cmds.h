#pragma once
// PHY / MDIO / loopback shell commands. MDIO is plain GPIO on core 0; frame
// tests run on core 1 through the EtherCAT request channel.
void ufc_phy_shell_init(void);
