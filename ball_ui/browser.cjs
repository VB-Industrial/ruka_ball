const { chromium } = require("playwright-core"),
  assert = require("assert");
(async () => {
  const b = await chromium.launch({
    executablePath: process.env.CHROME,
    args: ["--no-sandbox"],
  });
  try {
    const p = await b.newPage({
      viewport: { width: 365, height: 790 },
      hasTouch: true,
    });
    p.on("pageerror", console.error);
    await p.goto("http://127.0.0.1:18070");
    await p.waitForFunction(() => state);
    assert.equal(await p.title(), "СТАБИЛИЗАТОР ШАРИКА");
    await p.click("#power");
    await p.click("#calibrate", { timeout: 3000 });
    await p.click("#en");
    await p.waitForFunction(() => state?.mode === "calibrating");
    await p.click("#demo", { timeout: 5000 });
    await p.waitForFunction(() => state.mode === "demo");
    const rev = await p.evaluate(() => state.revision);
    await p.click("#ru");
    await p.click("#en");
    assert.equal(await p.evaluate(() => state.revision), rev);
    await p.reload();
    await p.waitForFunction(() => state?.mode === "demo");
    assert.equal(await p.title(), "BALL STABILIZER");
    await p.screenshot({ path: "preview.png" });
    const box = await p.locator("#plot").boundingBox();
    await p.touchscreen.tap(
      box.x + box.width / 2 + 40,
      box.y + box.height / 2 - 40,
    );
    await p.waitForFunction(
      () => state.mode === "stabilizing" && state.target.every((x) => x > 0),
    );
    await p.setViewportSize({ width: 320, height: 680 });
    for (const id of ["ru", "en"]) {
      await p.click("#" + id);
      assert(
        await p.evaluate(() => document.documentElement.scrollWidth === 320),
      );
      await p.click("#gear");
      assert(
        await p.evaluate(
          () =>
            document.querySelector("dialog").scrollWidth <=
            document.querySelector("dialog").clientWidth,
        ),
      );
      await p.click("#pidTab");
      assert.equal(await p.inputValue("#KpX"), "0.00025");
      assert.equal(await p.inputValue("#KiX"), "0.00001");
      assert.equal(await p.locator("#gains input").count(), 6);
      assert(
        await p.evaluate(
          () =>
            document.querySelector("dialog").scrollWidth <=
            document.querySelector("dialog").clientWidth,
        ),
      );
      await p.click("#applyPid");
      await p.waitForFunction(() => message === "confirmed", null, {
        timeout: 3000,
      });
      await p.click("#close");
    }
    await p.click("#power");
    await p.waitForFunction(() => state.mode === "stopped");
    console.log("OK");
  } finally {
    await b.close();
  }
})();
