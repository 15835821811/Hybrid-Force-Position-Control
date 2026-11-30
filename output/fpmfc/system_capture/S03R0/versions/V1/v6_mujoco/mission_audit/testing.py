"""Persisted preflight test invocation; all engine steps enter the budget."""
import re
import sys
import xml.etree.ElementTree as ET

from .common import PROJECT, OUT, Operation, save_new, audit_identity


def run_tests(label):
    import pytest
    if not re.fullmatch('[a-z0-9_]+', label):
        raise ValueError('Safe explicit test label required')
    path=OUT/'tests'/label
    path.mkdir(parents=True,exist_ok=False)
    with Operation('tests_'+label,20) as operation:
        code=pytest.main(['-q',str(PROJECT/'tests/test_s03r0_analytic.py'),
            str(PROJECT/'tests/test_s03r0_engine.py'),'-p','no:cacheprovider',
            '--junitxml='+str(path/'junit.xml')])
        steps=sum(getattr(module,'PHYSICS_STEPS',0) for name,module in list(sys.modules.items())
                  if name.endswith('test_s03r0_engine'))
        operation.tick(steps)
        tree=ET.parse(path/'junit.xml')
        cases=list(tree.iter('testcase'))
        failures=sum(1 for c in cases if c.find('failure') is not None or c.find('error') is not None)
        result=dict(status='PASS' if code==0 else 'FAIL',passed=code==0,tests=len(cases),failures=failures,
                    physics_steps=steps,identity=audit_identity(),pytest_exit_code=int(code))
        save_new(path/'result.json',result);operation.result=result
        if code:
            raise RuntimeError('Unit tests failed; original JUnit and source identity retained')
    return result
