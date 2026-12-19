import os
from contextlib import nullcontext
import tempfile
import unittest
from pathlib import Path
from runpy import run_path
from unittest.mock import patch
from uuid import uuid4

from fastapi.testclient import TestClient
from pymongo import MongoClient
from pymongo.errors import PyMongoError

from app.core.config import Settings
from app.database.mongo import MongoLineStorage
from app.main import app
from app.services.fleet import FleetDispatch


class MongoSettingsTests(unittest.TestCase):
    def test_final_api_command_loads_backend_dotenv_without_sqlite_path(self):
        root = Path(__file__).resolve().parents[3]
        api_command = run_path(str(root / "src/fab_run/cli.py"))["api_command"]
        with tempfile.TemporaryDirectory() as directory:
            dotenv = Path(directory) / ".env"
            dotenv.write_text("MONGODB_URI=mongodb://test:27017\nMONGODB_DB=fleet_db\n")
            env = {"FAB_STATIONS": str(Path(directory) / "stations.json")}
            api_command(env)
            with patch("app.core.config.BACKEND_ENV", dotenv), patch.dict(os.environ, env, clear=True):
                settings = Settings.from_env()
                self.assertEqual(settings.mongo_uri, "mongodb://test:27017")
                self.assertEqual(settings.mongo_database, "fleet_db")
                self.assertNotIn("FAB_DB", os.environ)

    def test_launcher_reads_backend_dotenv_and_explicit_environment_wins(self):
        with tempfile.TemporaryDirectory() as directory:
            dotenv = Path(directory) / ".env"
            dotenv.write_text("MONGODB_URI=mongodb://dotenv:27017\nMONGODB_DB=dotenv_db\n")
            with patch("app.core.config.BACKEND_ENV", dotenv), patch.dict(os.environ, {}, clear=True):
                self.assertFalse(Settings.from_env().mongo_uri)
                os.environ["FAB_LOAD_BACKEND_ENV"] = "1"
                settings = Settings.from_env()
                self.assertEqual(settings.mongo_uri, "mongodb://dotenv:27017")
                self.assertEqual(settings.mongo_database, "dotenv_db")
                self.assertNotIn(settings.mongo_uri, repr(settings))
                os.environ["FAB_MONGO_URI"] = "mongodb://process:27017"
                self.assertEqual(Settings.from_env().mongo_uri, "mongodb://process:27017")

    def test_configured_mongo_connection_failure_does_not_fall_back_to_sqlite(self):
        with tempfile.TemporaryDirectory() as directory:
            dotenv = Path(directory) / ".env"
            dotenv.write_text("MONGODB_URI=mongodb://test:27017\n")
            sqlite_path = Path(directory) / "fallback.sqlite3"
            env = {"FAB_LOAD_BACKEND_ENV": "1", "FAB_DB": str(sqlite_path)}
            with (
                patch("app.core.config.BACKEND_ENV", dotenv),
                patch.dict(os.environ, env, clear=True),
                patch("app.main.MongoLineStorage", side_effect=PyMongoError("connection failure")),
                self.assertRaisesRegex(RuntimeError, "MongoDB"),
                TestClient(app),
            ):
                pass
            self.assertFalse(sqlite_path.exists())


@unittest.skipUnless(os.getenv("FAB_TEST_MONGO_URI"), "requires a test MongoDB replica set")
class MongoStorageTests(unittest.TestCase):
    def test_batched_fleet_view_matches_regular_reads(self):
        uri = os.environ["FAB_TEST_MONGO_URI"]
        database = f"fabflow_test_{uuid4().hex}"
        storage = MongoLineStorage(uri, database, database)
        try:
            storage.bind_mode("fleet:dual")
            line = FleetDispatch(storage, 60, ("amr_1",), facilities={}, map_profile="dual")
            storage.assign("amr_1", "job", "pod_01", 0, 1, 3.0)
            storage.set_practice_phase("job", "to_tool")
            storage.add_stock_operation("edit", "add", "pod_02", "s1", "Slot_0", "s1", "Slot_0", 1.0)
            storage.add_scene_claim("stock", "edit", "scene")
            with patch.object(storage, "fleet_read_view", nullcontext):
                expected = line.state()
            self.assertEqual(line.state(), expected)
            storage.set_paused(True)
            self.assertTrue(line.state()["paused"])
        finally:
            try:
                storage.client.drop_database(database)
            finally:
                storage.close()

    def test_backend_starts_from_dotenv_and_keeps_work_across_restart(self):
        uri = os.environ["FAB_TEST_MONGO_URI"]
        database = f"fabflow_test_{uuid4().hex}"
        with tempfile.TemporaryDirectory() as directory, MongoClient(uri) as mongo:
            self.addCleanup((Path(__file__).resolve().parents[3] / "tmp/fabflow" /
                             f"mongo-{database}.lock").unlink, missing_ok=True)
            dotenv = Path(directory) / ".env"
            dotenv.write_text(f"MONGODB_URI={uri}\nMONGODB_DB={database}\n")
            sqlite_path = Path(directory) / "fallback.sqlite3"
            env = {"FAB_LOAD_BACKEND_ENV": "1", "FAB_DB": str(sqlite_path)}
            try:
                with patch("app.core.config.BACKEND_ENV", dotenv), patch.dict(os.environ, env, clear=True):
                    with TestClient(app) as client:
                        response = client.put("/api/control/line-paused", json={"active": True})
                        self.assertEqual(response.status_code, 200, response.text)
                        self.assertTrue(response.json()["paused"])
                        storage = app.state.line.storage
                        with self.assertRaises(ValueError), storage.transaction():
                            storage.assign("amr_1", "job", "pod_01", 0, 1, 3.0)
                            with storage.transaction():
                                storage.set_practice_phase("job", "loading")
                            raise ValueError("roll back both writes")
                        self.assertEqual(storage.jobs(), [])
                        self.assertIsNone(storage.practice_phase("job"))
                    with TestClient(app) as client:
                        response = client.get("/api/control/overview")
                        self.assertEqual(response.status_code, 200, response.text)
                        self.assertTrue(response.json()["paused"])
                self.assertTrue(mongo[database].settings.find_one({"_id": "line"})["paused"])
                self.assertFalse(sqlite_path.exists())
            finally:
                mongo.drop_database(database)
