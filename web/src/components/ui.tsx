export function Tag({ kind }: { kind: 'live' | 'demo' }) {
  return <span className={`tag tag-${kind}`}>{kind === 'live' ? 'LIVE' : 'DEMO'}</span>;
}
