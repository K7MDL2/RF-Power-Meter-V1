"""Desktop controls for read-only wattmeter EEPROM backups."""

import eeprom_backup_gui
import meter_backup


def backup_meter(parent, host, port):
    if not eeprom_backup_gui.messagebox.askyesno(
        "Meter backup",
        f"Back up saved EEPROM from {host}:{port} over UDP?\n\n"
        "Confirm this is the intended meter and has the experimental snapshot firmware. "
        "Older firmware cannot back up EEPROM and may redirect telemetry. "
        "Unsaved edits are not included.",
        parent=parent,
    ):
        return
    eeprom_backup_gui.backup(parent, host, port, "Meter",
                             meter_backup.read_meter, meter_backup.write_backup)


def inspect_meter_backup(parent):
    eeprom_backup_gui.inspect(parent, "Meter", meter_backup.read_backup,
                              meter_backup.describe_backups)
