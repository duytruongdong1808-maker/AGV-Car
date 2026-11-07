import { useEffect, useLayoutEffect, useState } from "react";

export type ThemePreference = "system" | "light" | "dark";
export type EffectiveTheme = "light" | "dark";

const THEME_STORAGE_KEY = "mecanum-dashboard-theme";

function storedTheme(): ThemePreference {
  try {
    const saved = window.localStorage.getItem(THEME_STORAGE_KEY);
    // The control room is dark unless the operator chose otherwise.
    return saved === "light" || saved === "system" ? saved : "dark";
  } catch {
    return "dark";
  }
}

export function useTheme() {
  const [theme, setTheme] = useState<ThemePreference>(storedTheme);
  const [systemPrefersDark, setSystemPrefersDark] = useState(
    () => window.matchMedia?.("(prefers-color-scheme: dark)").matches ?? true,
  );
  const effectiveTheme: EffectiveTheme =
    theme === "system" ? (systemPrefersDark ? "dark" : "light") : theme;

  useEffect(() => {
    const media = window.matchMedia("(prefers-color-scheme: dark)");
    const update = (event: MediaQueryListEvent) =>
      setSystemPrefersDark(event.matches);
    setSystemPrefersDark(media.matches);
    media.addEventListener("change", update);
    try {
      window.localStorage.setItem(THEME_STORAGE_KEY, theme);
    } catch {
      // Theme selection still applies for this page when storage is unavailable.
    }
    return () => media.removeEventListener("change", update);
  }, [theme]);

  useLayoutEffect(() => {
    document.documentElement.dataset.theme = effectiveTheme;
    document
      .querySelector('meta[name="theme-color"]')
      ?.setAttribute(
        "content",
        effectiveTheme === "dark" ? "#0b0f14" : "#eef1f5",
      );
  }, [effectiveTheme]);

  const cycleTheme = () =>
    setTheme((current) =>
      current === "dark" ? "light" : current === "light" ? "system" : "dark",
    );

  return { theme, effectiveTheme, cycleTheme };
}
