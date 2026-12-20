#!/usr/bin/env python3
"""Every ROS service in studio_service_table.hpp must reach the host through ControlApiGate::Run.

The gate is what answers "host is shutting down" and what Drain waits on, so a service that skips it could touch the
Core after shutdown. Source audit, like the IDL drift tests: the bodies live in an anonymous namespace.

usage: service_table_gate_audit.py <studio_service_table.hpp> <ros_studio_server.cpp>
       service_table_gate_audit.py --selftest
"""

import re
import sys


def table_methods(table):
    entries = re.findall(r'^\s*X\(\s*\w+\s*,\s*\w+\s*,\s*"(\w+)"\s*,\s*(\w+)\s*\)', table, re.M)
    if len(entries) < 20:
        raise SystemExit(f"FAIL: parsed only {len(entries)} table entries; parser out of date")
    return entries


def bodies(server):
    """method name -> body text for every method of ServiceBodies."""
    start = server.index("class ServiceBodies")
    end = server.index("\n};", start)
    text = server[start:end]
    parts = re.split(r"\ttemplate <class Req, class Res>\n\tbool (\w+)\(", text)
    return {parts[i]: parts[i + 1] for i in range(1, len(parts), 2)}


def audit(table, server):
    methods = bodies(server)
    problems = []
    for name, method in table_methods(table):
        if method not in methods:
            problems.append(f"{name}: ServiceBodies::{method} does not exist")
        elif "gate().Run(" not in methods[method]:
            problems.append(f"{name}: ServiceBodies::{method} does not go through gate().Run")
    return problems


TABLE = "".join(f'X(pkg, T{i}, "s{i}", M{i})\n' for i in range(20))


def server_with(skipping=None):
    out = "class ServiceBodies\n{\npublic:\n"
    for i in range(20):
        call = "return true;" if i == skipping else "return gate().Run(f);"
        out += (
            f"\ttemplate <class Req, class Res>\n\tbool M{i}(const Req &, Res &)\n\t{{ {call} }}\n"
        )
    return out + "};\n"


def selftest():
    assert audit(TABLE, server_with()) == [], "a fully gated table must pass"
    assert len(audit(TABLE, server_with(skipping=3))) == 1, "an ungated service must be reported"
    assert audit(
        TABLE.replace("M5", "Missing"), server_with()
    ), "a missing method must be reported"
    print("PASS selftest")


def main():
    if sys.argv[1:] == ["--selftest"]:
        return selftest()
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    problems = audit(open(sys.argv[1]).read(), open(sys.argv[2]).read())
    if problems:
        raise SystemExit("FAIL:\n  " + "\n  ".join(problems))
    print("PASS every table service goes through the gate")


if __name__ == "__main__":
    main()
