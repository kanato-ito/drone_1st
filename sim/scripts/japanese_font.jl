# 日本語が□にならないよう、入っている日本語フォントを使う（Mac は先頭の2つ）。Makie を読み込んだ後に include する。
const JAPANESE_FONTS = ("Hiragino Sans", "Hiragino Kaku Gothic ProN", "Noto Sans CJK JP", "IPAGothic", "Yu Gothic", "Meiryo")

function use_japanese_font()
    for name in JAPANESE_FONTS
        font = Makie.FreeTypeAbstraction.findfont(name)
        if font !== nothing && font.family_name == name   # findfont は名前が近いだけの別のフォントも返す
            set_theme!(fonts = (; regular = name, bold = name))
            return
        end
    end
end
