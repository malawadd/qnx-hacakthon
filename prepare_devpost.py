"""Write the Devpost copy with the owner's public repository and video links."""
import argparse
from pathlib import Path
import re
from urllib.parse import parse_qsl, quote, urlencode, urlsplit, urlunsplit

HERE = Path(__file__).resolve().parent
LINK = re.compile(r'\[([^]\n]+)\]\(([^)\n]+)\)')
TIME = re.compile(r'\*\*(\d{2}):(\d{2})\*\*')


def render(repo, revision, video):
    repo_url, film_url = urlsplit(repo), urlsplit(video)
    if repo_url.scheme != 'https' or repo_url.netloc != 'github.com' or len(repo_url.path.strip('/').split('/')) != 2:
        raise ValueError('Use the public HTTPS GitHub repository URL')
    if film_url.scheme != 'https' or film_url.netloc not in {'youtube.com','www.youtube.com','youtu.be','m.youtube.com'}:
        raise ValueError('Use the public YouTube video URL')
    if not re.fullmatch('[0-9a-fA-F]{40}', revision):
        raise ValueError('Supply the full public source commit from git rev-parse HEAD')
    base = 'https://github.com/' + repo_url.path.strip('/').removesuffix('.git')
    def link(match):
        label, href = match.groups()
        item = urlsplit(href)
        if item.scheme or not item.path:
            return match.group()
        if item.path == 'film/hold-position.mp4':
            return f'[{label}]({video})'
        source = (HERE/item.path).resolve()
        if not source.is_relative_to(HERE) or not source.is_file():
            raise ValueError('Missing public source: ' + item.path)
        if item.path == 'replay/index.html':
            return f'[{label} (download and open locally)]({base}/archive/{revision}.zip)'
        return f'[{label}]({base}/blob/{revision}/{quote(item.path,safe="/")})'
    def timestamp(match):
        mins, secs = map(int,match.groups())
        query = dict(parse_qsl(film_url.query))
        query['t'] = str(60*mins + secs) + 's'
        at = urlunsplit((film_url.scheme,film_url.netloc,film_url.path,urlencode(query),''))
        return f'[{mins:02d}:{secs:02d}]({at})'
    return TIME.sub(timestamp,LINK.sub(link,(HERE/'devpost-draft.md').read_text(encoding='utf8')))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('repo')
    parser.add_argument('commit')
    parser.add_argument('video')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    copy = render(args.repo,args.commit,args.video)
    with args.output.open('x',encoding='utf8') as output:
        output.write(copy)
