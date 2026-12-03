# Security

This is a **simulation and research project**. It is not intended to control physical machinery.

- The gateway (port 5200) and job manager (port 8000) have **no authentication**. The gateway binds to `127.0.0.1`; the job manager binds to `0.0.0.0` inside the host-networked container. Run the project only on a trusted machine and network.
- With host networking, LinuxCNC's own NML server listens on `0.0.0.0:5005`. Firewall it if the host is reachable from untrusted networks.
- The LinuxCNC container runs privileged.
- The e-stop chain is a software simulation, not a safety function. Connecting this software to real hardware requires a certified safety circuit and a full risk assessment.
- No credentials are needed or stored; `.env` (git-ignored) only holds UID/GID and `DISPLAY`.

To report a vulnerability, please open a GitHub issue without exploit details, or contact the maintainer through GitHub, and allow reasonable time for a fix before public disclosure.
