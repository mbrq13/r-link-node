import csv

from r_link.cli import teleop_main, validate_assets_main


def test_headless_script_records_episode(tmp_path) -> None:
    output = tmp_path / "episode.csv"
    assert validate_assets_main([]) == 0
    assert (
        teleop_main(
            [
                "--headless",
                "--steps",
                "60",
                "--no-realtime",
                "--script",
                "w,w,r,a,o,p",
                "--record",
                str(output),
            ]
        )
        == 0
    )
    rows = list(csv.DictReader(output.open(encoding="utf-8")))
    assert len(rows) == 60
    assert float(rows[-1]["target_x"]) > float(rows[0]["tcp_x"])
    assert float(rows[-1]["ik_error_m"]) < 0.002
