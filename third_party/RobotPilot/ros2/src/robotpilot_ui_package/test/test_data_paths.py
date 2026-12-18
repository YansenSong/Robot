from robotpilot_ui_package.data_paths import data_directory, setting


def test_existing_data_directory_remains_available(monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    legacy = tmp_path / ".openamr_ui"
    legacy.mkdir()
    assert data_directory() == str(legacy)

    current = tmp_path / ".robotpilot_ui"
    current.mkdir()
    assert data_directory() == str(current)


def test_new_environment_name_takes_precedence(monkeypatch):
    monkeypatch.setenv("OPENAMR_PLATFORM_DB", "/legacy/platform.sqlite3")
    monkeypatch.setenv("ROBOTPILOT_PLATFORM_DB", "/current/platform.sqlite3")
    assert setting("PLATFORM_DB", "unused") == "/current/platform.sqlite3"


def test_data_directory_can_be_configured_without_changing_home(monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    configured = tmp_path / "robotpilot-data"
    monkeypatch.setenv("ROBOTPILOT_DATA_DIR", str(configured))
    assert data_directory() == str(configured)

    monkeypatch.delenv("ROBOTPILOT_DATA_DIR")
    monkeypatch.setenv("OPENAMR_DATA_DIR", str(tmp_path / "legacy-data"))
    assert data_directory() == str(tmp_path / "legacy-data")
