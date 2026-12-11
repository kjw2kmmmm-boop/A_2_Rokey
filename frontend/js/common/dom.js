// 작은 DOM 헬퍼. 문자열은 항상 textContent 로 넣는다 (ROS/DB 에서 온 값을 HTML 로 해석하지 않기 위해).

/** el('div', 'class-a class-b', child1, '텍스트', ...) */
export function el(tag, className, ...children) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  for (const c of children) {
    if (c === null || c === undefined) continue;
    node.append(c instanceof Node ? c : document.createTextNode(String(c)));
  }
  return node;
}
