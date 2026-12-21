#!/usr/bin/env python3
"""Delete old content-hash CI image tags from Docker Hub.

Hash tags (<floating>-<hash12>, see docker_image_tag.sh) are immutable and shared by every push and PR with the same
inputs, so they are never deleted when a PR merges. They are pruned by age instead, and a tag whose digest is what a
floating tag points at today is always kept.

usage: docker_prune.py <namespace/repo> <keep_days> <dry_run: true|false>
env:   DOCKERHUB_USERNAME, DOCKERHUB_TOKEN (a token allowed to delete tags)
"""

import datetime
import json
import os
import re
import sys
import urllib.request

HUB = "https://hub.docker.com/v2"
HASH_TAG = re.compile(r"^[A-Za-z0-9_.]+-ci-mj[0-9.]+-[0-9a-f]{12}$")


def call(method, url, token=None, body=None):
    request = urllib.request.Request(url, method=method)
    request.add_header("Content-Type", "application/json")
    if token:
        request.add_header("Authorization", f"JWT {token}")
    data = json.dumps(body).encode() if body is not None else None
    with urllib.request.urlopen(request, data=data) as response:
        raw = response.read()
        return json.loads(raw) if raw else {}


def main():
    repo, keep_days, dry_run = sys.argv[1], int(sys.argv[2]), sys.argv[3] == "true"
    token = call(
        "POST",
        f"{HUB}/users/login",
        body={
            "username": os.environ["DOCKERHUB_USERNAME"],
            "password": os.environ["DOCKERHUB_TOKEN"],
        },
    )["token"]

    tags, url = [], f"{HUB}/repositories/{repo}/tags?page_size=100"
    while url:
        page = call("GET", url, token)
        tags += page["results"]
        url = page.get("next")

    floating_digests = {
        t["digest"]
        for t in tags
        if t.get("digest") and not HASH_TAG.match(t["name"]) and "-ci" in t["name"]
    }
    cutoff = datetime.datetime.now(datetime.timezone.utc) - datetime.timedelta(days=keep_days)

    for tag in sorted(tags, key=lambda t: t["last_updated"]):
        if not HASH_TAG.match(tag["name"]):
            continue
        updated = datetime.datetime.fromisoformat(tag["last_updated"].replace("Z", "+00:00"))
        if updated > cutoff:
            print(
                f"keep   {tag['name']} (updated {updated:%Y-%m-%d}, younger than {keep_days} days)"
            )
        elif tag.get("digest") in floating_digests:
            print(f"keep   {tag['name']} (a floating tag points at it)")
        else:
            print(
                f"{'would delete' if dry_run else 'delete'} {tag['name']} (updated {updated:%Y-%m-%d})"
            )
            if not dry_run:
                call("DELETE", f"{HUB}/repositories/{repo}/tags/{tag['name']}/", token)


if __name__ == "__main__":
    main()
