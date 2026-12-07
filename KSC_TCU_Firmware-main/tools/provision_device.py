#!/usr/bin/env python3
"""
provision_device.py - Alias and wrapper for tools/flash_tcu.py

Provides seamless CLI access to TCU NVS provisioning and flashing:
  - Sequential Auto-Provisioning:
      python3 tools/provision_device.py
      python3 tools/provision_device.py --name KTCU_0001 --port /dev/ttyACM1

  - Static Direct MQTT Credential Provisioning:
      python3 tools/provision_device.py --name KTCU_0001 --username <token_or_user> --password <pass>

  - Status and Dry-Run:
      python3 tools/provision_device.py --status
      python3 tools/provision_device.py --dry-run
"""
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
FLASH_TCU = os.path.join(SCRIPT_DIR, "flash_tcu.py")

if __name__ == "__main__":
    import flash_tcu
    flash_tcu.main()

