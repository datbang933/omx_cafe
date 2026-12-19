"""Keep every hook test away from the real Notion setup.

The hook reads NOTION_TOKEN / NOTION_PARENT_PAGE_ID or ~/.config/cafe-notion/. Without this
fixture, a test run on a PC where the user has put a token would send test blocks to Notion.
Subprocesses inherit os.environ, so monkeypatch covers run_hook() too.
"""
import pytest


@pytest.fixture(autouse=True)
def isolated_notion(tmp_path_factory, monkeypatch):
    folder = tmp_path_factory.mktemp('notion-config')
    monkeypatch.setenv('NOTION_CONFIG_DIR', str(folder))
    monkeypatch.delenv('NOTION_TOKEN', raising=False)
    monkeypatch.delenv('NOTION_PARENT_PAGE_ID', raising=False)
    monkeypatch.delenv('NOTION_SYNC_DEBUG', raising=False)
    monkeypatch.setenv('NOTION_API_BASE', 'http://127.0.0.1:9')  # discard port, never Notion
    return folder
