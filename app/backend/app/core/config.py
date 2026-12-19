import os
from dataclasses import dataclass, field
from pathlib import Path

from dotenv import dotenv_values


BACKEND_ENV = Path(__file__).resolve().parents[2] / ".env"


@dataclass(frozen=True)
class Settings:
    database_path: Path
    simulation_speed: float
    mongo_uri: str = field(default="", repr=False)
    mongo_database: str = ""

    @classmethod
    # 실행 스크립트가 설정한 DB 경로와 모사 배속을 서버 시작 시 읽습니다. 잘못된 배속은 실행 중에 처리하지 않고 초기화 단계에서 거부합니다.
    def from_env(cls):
        speed = float(os.getenv("FAB_SPEED", "60"))
        if not 0 < speed <= 3600:
            raise ValueError("FAB_SPEED must be in (0, 3600]")
        # API 단독 실행은 시연 DB와 분리된 개발 DB를 사용합니다.
        # 전체 실행 스크립트가 FAB_DB를 전달하면 해당 경로를 우선합니다.
        default_db = Path(__file__).resolve().parents[4] / "tmp/fabflow/practice.sqlite3"
        file_settings = {}
        if os.getenv("FAB_LOAD_BACKEND_ENV") == "1" and BACKEND_ENV.is_file():
            file_settings = dotenv_values(BACKEND_ENV)

        def mongo_setting(*names):
            for source in (os.environ, file_settings):
                for name in names:
                    if name in source:
                        return (source[name] or "").strip()
            return ""

        mongo_uri = mongo_setting("FAB_MONGO_URI", "MONGODB_URI")
        mongo_database = mongo_setting("FAB_MONGO_DB", "MONGODB_DB", "MONGODB_DATABASE")
        if mongo_database and not mongo_uri:
            raise ValueError("MongoDB DB 이름을 사용하려면 연결 URI를 함께 지정하세요.")
        return cls(Path(os.getenv("FAB_DB", default_db)), speed, mongo_uri, mongo_database)
