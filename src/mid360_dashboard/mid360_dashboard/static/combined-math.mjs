export const axes = ['x','y','z'];
export function validTranslation(value) {
  return !!value && axes.every(axis => typeof value[axis] === 'number' && Number.isFinite(value[axis]));
}
export function toWorld(value, axis, translation) {
  if (!Number.isFinite(value) || !validTranslation(translation) || !axes.includes(axis)) throw Error('位置无效');
  return value + translation[axis];
}
export function toLocal(value, axis, translation) {
  if (!Number.isFinite(value) || !validTranslation(translation) || !axes.includes(axis)) throw Error('位置无效');
  return value - translation[axis];
}
export function fresh(connected, lastAt, now, timeout=2000) {
  return connected && Number.isFinite(lastAt) && lastAt > 0 && now >= lastAt && now-lastAt <= timeout;
}
