export function pretty(value: string | null | undefined): string {
  if (!value) return "-";
  return value
    .replace(/[-_/]+/g, " ")
    .replace(/\b\w/g, (letter) => letter.toUpperCase());
}

export function yesNo(
  value: boolean | null | undefined,
  yes: string,
  no: string,
): string {
  return value === true ? yes : value === false ? no : "-";
}
