#!/usr/bin/env python3
"""Run the Just Move critic on a package written by `jm critique`, with a model of your choice.

    python jm_critic.py PACKAGE_DIR --provider anthropic|gemini|openai [--model NAME]

Reads PACKAGE_DIR/request.json (prompt + image files), sends the prompt and images to the provider,
and prints the critic's JSON verdict on stdout. Standard library only. Keys come from the
environment: ANTHROPIC_API_KEY, GEMINI_API_KEY (or GOOGLE_API_KEY), OPENAI_API_KEY.
Provider and model can also come from JM_CRITIC_PROVIDER and JM_CRITIC_MODEL, so

    JM_CRITIC_CMD="python tools/critic/jm_critic.py --provider gemini --model <id>"

makes `jm critique` run the critic by itself (it appends the package dir).
Gemini and OpenAI have no default model here: model names change often, so name one.
"""
import argparse
import base64
import json
import os
import sys
import urllib.error
import urllib.request

DEFAULT_MODEL = {"anthropic": "claude-sonnet-5-5"}


def post(url, body, headers):
    req = urllib.request.Request(url, data=json.dumps(body).encode(), headers={"content-type": "application/json", **headers})
    try:
        with urllib.request.urlopen(req, timeout=300) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        sys.exit(f"{url.split('?')[0]}: HTTP {e.code}: {e.read().decode(errors='replace')[:800]}")


def images(pkg, req):
    out = []
    for im in req["images"]:
        p = os.path.join(pkg, im["file"])
        ext = os.path.splitext(p)[1].lower()
        mime = {".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".webp": "image/webp"}.get(ext, "image/png")
        with open(p, "rb") as f:
            out.append((im["file"], mime, base64.b64encode(f.read()).decode()))
    return out


def key(*names):
    for n in names:
        if os.environ.get(n):
            return os.environ[n]
    sys.exit(f"set {' or '.join(names)}")


def run(provider, model, pkg):
    with open(os.path.join(pkg, "request.json"), encoding="utf-8") as f:
        req = json.load(f)
    prompt, imgs = req["prompt"], images(pkg, req)
    if provider == "anthropic":
        content = []
        for name, mime, data in imgs:
            content += [{"type": "text", "text": f"Image `{name}`:"}, {"type": "image", "source": {"type": "base64", "media_type": mime, "data": data}}]
        content.append({"type": "text", "text": prompt})
        r = post("https://api.anthropic.com/v1/messages", {"model": model, "max_tokens": 4096, "messages": [{"role": "user", "content": content}]},
                 {"x-api-key": key("ANTHROPIC_API_KEY"), "anthropic-version": "2023-06-01"})
        return "".join(b.get("text", "") for b in r.get("content", []))
    if provider == "gemini":
        parts = []
        for name, mime, data in imgs:
            parts += [{"text": f"Image `{name}`:"}, {"inline_data": {"mime_type": mime, "data": data}}]
        parts.append({"text": prompt})
        r = post(f"https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent",
                 {"contents": [{"role": "user", "parts": parts}], "generationConfig": {"responseMimeType": "application/json"}},
                 {"x-goog-api-key": key("GEMINI_API_KEY", "GOOGLE_API_KEY")})
        return "".join(p.get("text", "") for c in r.get("candidates", []) for p in c.get("content", {}).get("parts", []))
    if provider == "openai":
        content = []
        for name, mime, data in imgs:
            content += [{"type": "text", "text": f"Image `{name}`:"}, {"type": "image_url", "image_url": {"url": f"data:{mime};base64,{data}"}}]
        content.append({"type": "text", "text": prompt})
        r = post("https://api.openai.com/v1/chat/completions", {"model": model, "messages": [{"role": "user", "content": content}], "response_format": {"type": "json_object"}},
                 {"authorization": f"Bearer {key('OPENAI_API_KEY')}"})
        return r["choices"][0]["message"]["content"]
    sys.exit(f"unknown provider {provider}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("package")
    ap.add_argument("--provider", default=os.environ.get("JM_CRITIC_PROVIDER"), choices=["anthropic", "gemini", "openai"])
    ap.add_argument("--model", default=os.environ.get("JM_CRITIC_MODEL"))
    a = ap.parse_args()
    if not a.provider:
        sys.exit("--provider (or JM_CRITIC_PROVIDER) is required")
    model = a.model or DEFAULT_MODEL.get(a.provider) or sys.exit(f"--model (or JM_CRITIC_MODEL) is required for {a.provider}")
    print(run(a.provider, model, a.package))


if __name__ == "__main__":
    main()
