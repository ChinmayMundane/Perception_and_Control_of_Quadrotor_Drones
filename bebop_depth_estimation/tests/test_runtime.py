import json
from pathlib import Path
import os
import shutil
import subprocess
from unittest.mock import patch

import pytest
from bebop_depth_estimation.runtime import configure_cpu_threads, profile, select_cpu_cores


@pytest.mark.parametrize('device,size,rate', [('cpu',350,10.), ('cuda',518,30.)])
def test_automatic_profile(device,size,rate):
    assert profile(device) == (size,rate)


def test_profile_allows_explicit_overrides():
    assert profile('cpu','392','20') == (392,20.)
    assert profile('cuda',350,10) == (350,10.)


@pytest.mark.parametrize('size,rate', [(351,10),(28,10),(350,0),(350,float('nan'))])
def test_invalid_profile_rejected(size,rate):
    with pytest.raises(ValueError):
        profile('cpu',size,rate)


def make_cpu(root,cpu,core,freq):
    base=root/('cpu%d'%cpu)
    for name,value in [('topology/core_id',core),('topology/physical_package_id',0),('cpufreq/cpuinfo_max_freq',freq)]:
        path=base/name
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(str(value))


def test_affinity_prefers_physical_performance_cores_and_respects_allowed(tmp_path):
    for cpu,core,freq in [(0,0,5000),(1,0,5000),(2,1,4900),(3,1,4900),(4,2,3800),(5,3,3800)]:
        make_cpu(tmp_path,cpu,core,freq)
    assert select_cpu_cores({0,1,2,3,4,5},4,tmp_path) == [0,2]
    assert select_cpu_cores({1,3,4},4,tmp_path) == [1,3]
    assert select_cpu_cores({4,5},4,tmp_path) == [4,5]


def test_unknown_topology_does_not_guess_cpu_numbers(tmp_path):
    assert select_cpu_cores({0,1,2},4,tmp_path) == []


def test_affinity_application_and_opt_out():
    with patch('bebop_depth_estimation.runtime.os.sched_getaffinity',return_value={1,3}), \
         patch('bebop_depth_estimation.runtime.select_cpu_cores',return_value=[1,3]), \
         patch('bebop_depth_estimation.runtime.os.sched_setaffinity') as set_affinity:
        assert configure_cpu_threads(4) == (2,[1,3])
        set_affinity.assert_called_once_with(0,[1,3])
        set_affinity.reset_mock()
        assert configure_cpu_threads(4,'none') == (4,[])
        set_affinity.assert_not_called()


def test_affinity_permission_failure_uses_scheduler():
    with patch('bebop_depth_estimation.runtime.os.sched_getaffinity',side_effect=PermissionError):
        assert configure_cpu_threads(4) == (4,[])


def fake_python(path):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text('#!/usr/bin/env python3\nimport os,sys,json\nprint(json.dumps({"args":sys.argv[1:],"omp":os.environ.get("OMP_WAIT_POLICY"),"blas":os.environ.get("OPENBLAS_NUM_THREADS")}))\n')
    path.chmod(0o755)
    return path


@pytest.mark.parametrize('mode',['explicit','active','workspace'])
def test_launcher_environment_and_argument_preservation(tmp_path,mode):
    launcher=tmp_path/'ws/src/depth/scripts/run_depth_node.sh'
    launcher.parent.mkdir(parents=True)
    shutil.copyfile(Path(__file__).resolve().parents[1]/'scripts/run_depth_node.sh',launcher)
    python=fake_python(tmp_path/'ws/.venv-depth/bin/python')
    env={**os.environ,'OMP_WAIT_POLICY':'ACTIVE','VIRTUAL_ENV':''}
    explicit=''
    if mode=='explicit':
        python=fake_python(tmp_path/'custom env/bin/python')
        explicit=str(python)
    elif mode=='active':
        python=fake_python(tmp_path/'active env/bin/python')
        env['VIRTUAL_ENV']=str(python.parent.parent)
    output=subprocess.check_output(['bash',str(launcher),explicit,'node with spaces.py','__name:=depth'],text=True,env=env)
    assert output.splitlines()[0] == 'Depth interpreter: '+str(python)
    result=json.loads(output.splitlines()[-1])
    assert result=={'args':['node with spaces.py','__name:=depth'],'omp':'ACTIVE','blas':'1'}
