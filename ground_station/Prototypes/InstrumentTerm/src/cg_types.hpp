#pragma once

#include <CoreGraphics/CoreGraphics.h>
#include <CoreText/CoreText.h>

#include <memory>

/// Core Graphics・Core Text のものを、使い終わったら自動で手放すための型。
/// 名前に Create や Copy が付く関数の戻り値は、必ずこれで受ける。

struct CFReleaser {
    void operator()(CFTypeRef object) const { CFRelease(object); }
};

using Context = std::unique_ptr<CGContext, CFReleaser>;
using ColorSpace = std::unique_ptr<CGColorSpace, CFReleaser>;
using Font = std::unique_ptr<const __CTFont, CFReleaser>;
using FontDescriptor = std::unique_ptr<const __CTFontDescriptor, CFReleaser>;
using TextLine = std::unique_ptr<const __CTLine, CFReleaser>;
using CFString = std::unique_ptr<const __CFString, CFReleaser>;
using CFNumber = std::unique_ptr<const __CFNumber, CFReleaser>;
using CFDictionary = std::unique_ptr<const __CFDictionary, CFReleaser>;
using CFArray = std::unique_ptr<const __CFArray, CFReleaser>;
using CFAttributedText = std::unique_ptr<const __CFAttributedString, CFReleaser>;

/// 絵の設定（回転・ずらし・切り抜き・色）を覚えておき、このブロックを抜けるときに元へ戻す。
class SavedState {
public:
    explicit SavedState(CGContextRef context) : context_(context) { CGContextSaveGState(context_); }
    ~SavedState() { CGContextRestoreGState(context_); }
    SavedState(const SavedState&) = delete;
    SavedState& operator=(const SavedState&) = delete;

private:
    CGContextRef context_;
};
