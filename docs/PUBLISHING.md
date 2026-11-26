# GitHubへのPush

VDX6740ファン制御のソースと技術資料は、GitHubの非公開リポジトリで管理します。

## Push前に確認する内容

`README.md`、`docs/analysis.ja.md`、`LICENSE`を読み、実験版としての制約、送信する内容、MITライセンスが意図に合っていることを確認します。接続先や認証情報を含むシリアルログと、個人ブログ向けの記事はこのフォルダの外で管理します。

## GitHub CLIを使う場合

GitとGitHub CLIが使える端末で、このフォルダをカレントディレクトリにして実行します。GitHubへの認証が必要な場合は、先に`gh auth login`を実行します。

```sh
python -m unittest discover -s tests -p "test_*.py"
git status --short
git remote -v
gh repo view yattuLizard/vdx6740-fanctl --json visibility
```

`origin`の宛先と`PRIVATE`表示を確認し、送信する変更をコミットしてから`git push origin main`を実行します。
