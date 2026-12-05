"""Change the wired-Ethernet IPv4 address of a Kinova Gen3 arm via the Kortex API (2.6).

Usage:
    PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python \
    ~/kvenv/bin/python scripts/kinova_set_ip.py --current 192.168.1.10 --new 192.168.1.11 --apply

Without --apply it only prints the current settings.
Connect only ONE arm while running this (both ship on 192.168.1.10).
Power-cycle the arm afterwards for the new address to take effect.
"""
import argparse
import ipaddress

from kortex_api.RouterClient import RouterClient
from kortex_api.SessionManager import SessionManager
from kortex_api.TCPTransport import TCPTransport
from kortex_api.autogen.client_stubs.BaseClientRpc import BaseClient
from kortex_api.autogen.messages import Base_pb2, Session_pb2


def to_int(ip: str) -> int:
    return int(ipaddress.IPv4Address(ip))


def to_str(n: int) -> str:
    return str(ipaddress.IPv4Address(n))


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--current", default="192.168.1.10")
    p.add_argument("--new")
    p.add_argument("--netmask", default="255.255.255.0")
    p.add_argument("--gateway", default="192.168.1.1")
    p.add_argument("--user", default="admin")
    p.add_argument("--password", default="admin")
    p.add_argument("--apply", action="store_true")
    args = p.parse_args()

    transport = TCPTransport()
    router = RouterClient(transport, lambda e: print("router error:", e))
    transport.connect(args.current, 10000)

    info = Session_pb2.CreateSessionInfo()
    info.username = args.user
    info.password = args.password
    info.session_inactivity_timeout = 60000
    info.connection_inactivity_timeout = 2000
    session = SessionManager(router)
    session.CreateSession(info)

    try:
        base = BaseClient(router)
        handle = Base_pb2.NetworkHandle()
        # RJ45 Ethernet port. (The micro-USB link is fixed at 192.168.1.10 and cannot be changed.)
        handle.type = Base_pb2.WIRED_ETHERNET

        cur = base.GetIPv4Configuration(handle)
        print(f"Current: ip={to_str(cur.ip_address)} mask={to_str(cur.subnet_mask)} "
              f"gw={to_str(cur.default_gateway)} dhcp={cur.dhcp_enabled}")

        if not (args.apply and args.new):
            print("Dry run (pass --new X --apply to change).")
            return

        full = Base_pb2.FullIPv4Configuration()
        full.handle.CopyFrom(handle)
        full.ipv4_configuration.ip_address = to_int(args.new)
        full.ipv4_configuration.subnet_mask = to_int(args.netmask)
        full.ipv4_configuration.default_gateway = to_int(args.gateway)
        full.ipv4_configuration.dhcp_enabled = False
        base.SetIPv4Configuration(full)

        new = base.GetIPv4Configuration(handle)
        print(f"Stored:  ip={to_str(new.ip_address)} mask={to_str(new.subnet_mask)} "
              f"gw={to_str(new.default_gateway)} dhcp={new.dhcp_enabled}")
        print(f"Done. Power-cycle the arm; it will then answer at {args.new}.")
    finally:
        session.CloseSession()
        transport.disconnect()


if __name__ == "__main__":
    main()
