import subprocess

import pytest

from agv_base_driver.FirstAutoTestV8 import prepared_stage_speed_test as script


@pytest.mark.parametrize("arguments,reverse", [([], False), (["--return"], True)])
def test_each_group_prepares_then_keeps_parameters_for_round_trip(arguments, reverse, monkeypatch):
    commands = []

    def run(command, **kwargs):
        assert kwargs == {"check": True}
        commands.append(command)

    monkeypatch.setattr(script.subprocess, "run", run)
    script.main(arguments)
    assert len(commands) == 4
    for offset, name in enumerate(("loading_route2", "return")):
        prepare, execute = commands[offset * 2:offset * 2 + 2]
        assert prepare[3].endswith(".prepare_motion_parameters")
        assert execute[3].endswith(".return_to_28_test")
        assert prepare[prepare.index("--profile-name") + 1] == name
        assert execute[execute.index("--profile-name") + 1] == name
        assert "--keep-controller-parameters" in execute
        assert ("--return" in execute) == reverse
        assert execute[execute.index("--round-trips") + 1] == "1"
        assert "--write-profile" not in execute


@pytest.mark.parametrize("failed_step", [1, 2, 3, 4])
def test_failed_step_stops_remaining_commands(monkeypatch, failed_step):
    commands = []

    def run(command, **_kwargs):
        commands.append(command)
        if len(commands) == failed_step:
            raise subprocess.CalledProcessError(1, command)

    monkeypatch.setattr(script.subprocess, "run", run)
    with pytest.raises(subprocess.CalledProcessError):
        script.main([])
    assert len(commands) == failed_step


def test_dry_run_never_starts_subprocess(monkeypatch, capsys):
    monkeypatch.setattr(script.subprocess, "run", lambda *_args, **_kwargs: pytest.fail("不得启动子程序"))
    script.main(["--dry-run"])
    output = capsys.readouterr().out
    assert "参数组=loading_route2" in output
    assert "参数组=return" in output
    assert "总第1、2程" in output
    assert "总第3、4程" in output
    assert output.count("--round-trips 1") == 2
    assert "干运行结束，未连接车辆" in output
