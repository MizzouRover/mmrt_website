# mizzourover.com

The Mizzou Mars Rover Team website. It's plain HTML and CSS, hosted free on GitHub Pages. There is nothing to install.

## Change something

1. Open the file below on GitHub and click the pencil icon.
2. Edit the text. Keep the spacing at the start of each line.
3. Click **Commit changes**. The site updates in a minute or two.

| To change | Edit |
| --- | --- |
| Intro, meeting time, new member meetings, email, Instagram, donate link | `_data/site.yml` |
| People and roles | `_data/team.yml` |
| Partners | `_data/partners.yml` |
| Docs and code links | `_data/docs.yml` |
| Game leaderboard | `_data/leaderboard.yml` |
| Examples of what a donation buys | `_data/gifts.yml` |

To add a picture or PDF, open its folder in `assets`, then click **Add file > Upload files**.

If a change doesn't show up, open the **Actions** tab. A red X means there's a typo, usually a missing space or colon, or a colon inside the text (put quotes around that text). The old site stays up until it's fixed. To undo a change, open it under **Commits** and restore the old text.

## Every year

- Update `_data/site.yml` and `_data/team.yml`.
- Remove past partners and add new ones.
- Give the new officers access to this repo and to the GoDaddy account that holds mizzourover.com. Turn on auto-renew there. If the domain lapses, the site address stops working.

## Everything else

- The partnership packet is `assets/docs/mmrt-partnership-packet.pdf`. Replace that file and keep its name.
- Photos are in `assets/img/photos`, saved as WebP. The moving photos on the home page are listed in `_data/photos.yml`. Add, remove or reorder lines there. To swap any other photo, keep its name and shape.
- The spinning rover on Home is 36 pictures in `assets/img/spin`, one every 10 degrees. `assets/js/spin.js` turns it.
- "Drive" is `drive.html`: the turning arm (`assets/img/arm`, played by `assets/js/turn.js`), the leaderboard and the play counts (`assets/js/scores.js`). The game itself is `play.html` plus the files in `assets/sim`. Those are generated from the arm and rover CAD, so don't edit them by hand. To remove the game, delete all of these, the links in `index.html` and "Drive" in `_layouts/default.html`. The clip on Home is `assets/img/drive.mp4`.
- The turning wheel on Docs is 72 pictures in `assets/img/wheel`, played by `assets/js/turn.js`.
- The magazine covers are `assets/img/packet-cover.webp` and `assets/img/pdr-cover.webp`. Update them when those PDFs change.
- The posters by "Join the team" are `assets/img/poster.webp` and `assets/img/poster-2.webp`. Replace them each semester, and update their descriptions in `index.html` and `new_members` in `_data/site.yml`.
- Addresses have no `.html` (GitHub Pages serves `drive.html` at `/drive`), so link to `/drive`, not `/drive.html`. Old links still work.
- Pages: `index.html`, `team.html`, `partners.html`, `docs.html`, `donate.html`
- Header and footer: `_layouts/default.html`
- Colors, type and layout: `assets/css/site.css`

GitHub fills the pages in from the `_data` files using Jekyll, which is built into GitHub Pages.

This repo is public. Don't add anything private, including budgets that name partners.
