import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { navItem } from "../app/navigation";
import type { HealthPanelModel } from "../lib/healthPanel";
import { StatusBar } from "./StatusBar";

const ATTENTION: HealthPanelModel = {
  tone: "warn",
  headline: "2 of 10 need attention",
  pillLabel: "2 need attention",
  rows: [],
};

function render({
  health = ATTENTION,
  lidarPage = false,
}: {
  health?: HealthPanelModel;
  lidarPage?: boolean;
} = {}) {
  return renderToStaticMarkup(
    <StatusBar
      page={navItem(lidarPage ? "lidar" : "overview")}
      health={health}
      lidarPage={lidarPage}
      theme="dark"
      menuOpen={false}
      onMenu={() => {}}
      onThemeCycle={() => {}}
      onShowOverview={() => {}}
    />,
  );
}

describe("status bar", () => {
  it("shows one pill carrying the health label and tone", () => {
    const markup = render();
    expect(markup).toContain("2 need attention");
    expect(markup).toContain("2 of 10 need attention");
    expect(markup).toContain("tone-warn");
    expect(markup.match(/class="status-pill/g) ?? []).toHaveLength(1);
    expect(markup).not.toContain('class="readout');
  });

  it("makes the pill a button that leads to the overview", () => {
    expect(render()).toMatch(/<button[^>]*class="status-pill tone-warn"/);
  });

  it("keeps the neutral LiDAR notice on the LiDAR page", () => {
    const markup = render({ lidarPage: true });
    expect(markup).toContain("Status shown in radar");
    expect(markup).toContain("tone-neutral");
    expect(markup).not.toContain("2 need attention");
    expect(markup).not.toMatch(/<button[^>]*class="status-pill/);
  });
});
