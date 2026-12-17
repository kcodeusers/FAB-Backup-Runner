export function requiredElement<T extends Element = HTMLElement>(root: ParentNode, id: string): T {
  const element = root.querySelector<T>('#' + id);
  if (!element) throw new Error('필요한 화면 요소가 없습니다: ' + id);
  return element;
}
