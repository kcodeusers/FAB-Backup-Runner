import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

from app.core.access import operator_access
from app.main import app


class DashboardRoutes(unittest.TestCase):
    def setUp(self):
        # Exercise the real route table without starting the dispatch lifespan.
        self.client = TestClient(app, follow_redirects=False)
        self.addCleanup(self.client.close)

    @patch.dict("os.environ", {"FAB_NEXT_PORT": "3000"})
    @patch("app.main.HTTPConnection")
    def test_root_serves_dashboard_with_or_without_demo_query(self, http_connection):
        upstream = http_connection.return_value
        upstream_response = upstream.getresponse.return_value.__enter__.return_value
        upstream_response.status = 200
        upstream_response.read.return_value = b"<html>3DX dashboard</html>"
        upstream_response.getheader.side_effect = {"content-type": "text/html"}.get

        with patch.dict(app.dependency_overrides, {operator_access: lambda: None}):
            for url in ("/", "/?demo=1"):
                with self.subTest(url=url):
                    upstream.request.reset_mock()
                    response = self.client.get(url)

                    self.assertEqual(response.status_code, 200)
                    self.assertEqual(response.headers["content-type"], "text/html")
                    self.assertEqual(response.content, b"<html>3DX dashboard</html>")
                    upstream.request.assert_called_once_with("GET", url, headers={})

    @patch.dict("os.environ", {"FAB_NEXT_PORT": "3000"})
    @patch("app.main.HTTPConnection")
    def test_legacy_dashboard_paths_return_404_without_contacting_next(self, http_connection):
        for path in ("/v2.html", "/v2/html"):
            for query in ("", "?demo=1"):
                with self.subTest(path=path, query=query):
                    response = self.client.get(path + query)

                    self.assertEqual(response.status_code, 404)
        http_connection.assert_not_called()


if __name__ == "__main__":
    unittest.main()
