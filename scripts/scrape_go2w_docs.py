#!/usr/bin/env python3
"""
Scrape the Unitree Go2-W developer guide and save each page as markdown.
Output: docs/go2w/<slug>.md
"""

import re
import time
from pathlib import Path
from urllib.parse import urlparse

from playwright.sync_api import sync_playwright

OUT_DIR = Path(__file__).parent.parent / "docs" / "go2w"
OUT_DIR.mkdir(parents=True, exist_ok=True)

PAGES = {
    "About Go2-W": "https://support.unitree.com/home/en/Go2-W_developer/about_Go2-W",
    "Operation Guide": "https://support.unitree.com/home/en/Go2-W_developer/Operation_guide",
    "SDK Concepts": "https://support.unitree.com/home/en/Go2-W_developer/SDK_Concepts",
    "Obtain SDK": "https://support.unitree.com/home/en/Go2-W_developer/Obtain_SDK",
    "Quick Start": "https://support.unitree.com/home/en/Go2-W_developer/Quick_Start",
    "App Binding": "https://support.unitree.com/home/en/Go2-W_developer/App_binding",
    "DDS Services Interface": "https://support.unitree.com/home/en/Go2-W_developer/DDS_services",
    "RobotStateClient Interface": "https://support.unitree.com/home/en/Go2-W_developer/RobotStateClient",
    "Basic Services Interface": "https://support.unitree.com/home/en/Go2-W_developer/Basic_services",
    "Sports Services Interface": "https://support.unitree.com/home/en/Go2-W_developer/sports_services",
    "Fault Services Interface": "https://support.unitree.com/home/en/Go2-W_developer/Fault_service",
    "ROS2 Services Interface": "https://support.unitree.com/home/en/Go2-W_developer/ROS2_service",
    "Python Services Interface": "https://support.unitree.com/home/en/Go2-W_developer/Python",
    "DDS Communication": "https://support.unitree.com/home/en/Go2-W_developer/DDS_communication",
    "High Motion Control": "https://support.unitree.com/home/en/Go2-W_developer/High_motion_control",
    "Basic Motion Control": "https://support.unitree.com/home/en/Go2-W_developer/Basic_motion_control",
    "Debugging Specification": "https://support.unitree.com/home/en/Go2-W_developer/debugging_specification",
}


def url_to_filename(url: str) -> str:
    slug = urlparse(url).path.strip("/").split("/")[-1]
    return slug + ".md"


def page_to_markdown(page, title: str) -> str:
    content = page.evaluate("""() => {
        // Clone body, remove nav/header/footer/scripts/styles
        const clone = document.body.cloneNode(true);
        ['nav', 'header', 'footer', 'script', 'style'].forEach(tag => {
            clone.querySelectorAll(tag).forEach(el => el.remove());
        });
        // Remove left sidebar (x < 350px in original)
        // Try known content containers
        const selectors = ['article', 'main', '.doc-content', '.markdown-body', '#content', '.page-content'];
        for (const sel of selectors) {
            const el = document.querySelector(sel);
            if (el && el.innerText.trim().length > 200) return el.innerText.trim();
        }
        // Fallback: find the main content div (right side of page)
        const divs = Array.from(document.querySelectorAll('div'));
        for (const div of divs) {
            const rect = div.getBoundingClientRect();
            if (rect.x > 300 && div.innerText.trim().length > 500) {
                return div.innerText.trim();
            }
        }
        return clone.innerText.trim();
    }""")
    return f"# {title}\n\nSource: {page.url}\n\n---\n\n{content}\n"


def scrape():
    with sync_playwright() as p:
        browser = p.chromium.launch(
            headless=False,
            args=["--disable-blink-features=AutomationControlled"],
        )
        context = browser.new_context(
            user_agent=(
                "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 "
                "(KHTML, like Gecko) Chrome/124.0.0.0 Safari/537.36"
            ),
            locale="en-US",
            extra_http_headers={"Accept-Language": "en-US,en;q=0.9"},
        )
        context.add_init_script(
            "Object.defineProperty(navigator, 'webdriver', {get: () => undefined})"
        )
        page = context.new_page()

        for title, url in PAGES.items():
            print(f"  Fetching: {title} ...")
            try:
                page.goto(url, wait_until="networkidle", timeout=30000)
                time.sleep(1.5)
            except Exception as e:
                print(f"  ERROR loading {url}: {e}")
                continue

            md = page_to_markdown(page, title)
            fname = url_to_filename(url)
            out_path = OUT_DIR / fname
            out_path.write_text(md, encoding="utf-8")
            print(f"  Saved  -> docs/go2w/{fname} ({len(md)} chars)")

        browser.close()

    print(f"\nDone. {len(PAGES)} pages saved to {OUT_DIR}")


if __name__ == "__main__":
    scrape()
