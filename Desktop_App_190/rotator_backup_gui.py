"""Desktop controls for read-only rotator EEPROM backups."""

import eeprom_backup_gui
import rotator_backup


def backup_rotator(parent, host, port):
    eeprom_backup_gui.backup(parent, host, port, "Rotator",
                             rotator_backup.read_rotator, rotator_backup.write_backup)


def inspect_rotator_backup(parent):
    eeprom_backup_gui.inspect(parent, "Rotator", rotator_backup.read_backup,
                              rotator_backup.describe_backups)
