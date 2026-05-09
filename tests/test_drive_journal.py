from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.interface import CommandEnvelope, DriveController
from sn15_drive.journal import DriveJournal, read_journal
from sn15_navigation.controller import VelocityCommand


class DriveJournalTests(TestCase):
    def test_records_command_results(self) -> None:
        with TemporaryDirectory() as tmpdir:
            journal_path = Path(tmpdir) / "drive.jsonl"
            controller = DriveController(journal=DriveJournal(journal_path))

            controller.submit(CommandEnvelope.now(VelocityCommand(0.1, 0.0)))

            events = read_journal(journal_path)
            self.assertEqual(events[-1]["event"], "command_rejected")
            self.assertEqual(events[-1]["result"]["reason"], "drive is not armed")
