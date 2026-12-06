#include "video.h"

#import <AVFoundation/AVFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>

#include <cstring>

// What macOS needs kept while a film is being made.
struct VideoWriter::State {
    AVAssetWriter* writer = nil;                           // the file
    AVAssetWriterInput* input = nil;                       // its one track, of video
    AVAssetWriterInputPixelBufferAdaptor* adaptor = nil;   // takes plain pictures and hands them to the encoder
};

VideoWriter::VideoWriter() {}

VideoWriter::~VideoWriter() {
    std::string ignored;
    finish(ignored);
}

bool VideoWriter::start(const std::string& path, int width, int height, std::string& error) {
    std::string ignored;
    finish(ignored);
    @autoreleasepool {
        sourceWidth_ = width, sourceHeight_ = height;
        width_ = width - width % 2, height_ = height - height % 2;
        if (width_ < 2 || height_ < 2) {
            error = "the window is too small to film";
            return false;
        }
        NSURL* file = [NSURL fileURLWithPath:[NSString stringWithUTF8String:path.c_str()]];
        [[NSFileManager defaultManager] removeItemAtURL:file error:nil];
        NSError* problem = nil;
        AVAssetWriter* writer = [[AVAssetWriter alloc] initWithURL:file fileType:AVFileTypeMPEG4 error:&problem];
        if (!writer) {
            error = std::string("cannot make ") + path + ": " + (problem ? problem.localizedDescription.UTF8String : "unknown reason");
            return false;
        }
        // About four bits a second for every pixel: sharp enough that the panel's small letters stay readable.
        NSDictionary* compression = @{
            AVVideoAverageBitRateKey : @(static_cast<long long>(width_) * height_ * 4),
            AVVideoExpectedSourceFrameRateKey : @60,
            AVVideoMaxKeyFrameIntervalKey : @120,
        };
        NSDictionary* settings = @{
            AVVideoCodecKey : AVVideoCodecTypeH264,
            AVVideoWidthKey : @(width_),
            AVVideoHeightKey : @(height_),
            AVVideoCompressionPropertiesKey : compression,
        };
        AVAssetWriterInput* input = [AVAssetWriterInput assetWriterInputWithMediaType:AVMediaTypeVideo outputSettings:settings];
        input.expectsMediaDataInRealTime = YES;  // pictures arrive as they are drawn; never hold the frame loop up for the encoder
        NSDictionary* pictures = @{
            (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA),
            (id)kCVPixelBufferWidthKey : @(width_),
            (id)kCVPixelBufferHeightKey : @(height_),
        };
        AVAssetWriterInputPixelBufferAdaptor* adaptor =
            [AVAssetWriterInputPixelBufferAdaptor assetWriterInputPixelBufferAdaptorWithAssetWriterInput:input sourcePixelBufferAttributes:pictures];
        if (![writer canAddInput:input]) {
            error = "the encoder will not take pictures of this size";
            return false;
        }
        [writer addInput:input];
        if (![writer startWriting]) {
            error = std::string("cannot write ") + path + ": " + (writer.error ? writer.error.localizedDescription.UTF8String : "unknown reason");
            return false;
        }
        [writer startSessionAtSourceTime:kCMTimeZero];
        state_ = new State;
        state_->writer = writer, state_->input = input, state_->adaptor = adaptor;
        frames_ = 0, last_ = -1;
    }
    return true;
}

bool VideoWriter::add(const unsigned char* bgra, double seconds) {
    if (!state_) return false;
    @autoreleasepool {
        if (!state_->input.readyForMoreMediaData || !state_->adaptor.pixelBufferPool) return false;
        // Every picture must be later than the one before it.
        if (seconds <= last_) seconds = last_ + 1.0 / 600;
        CVPixelBufferRef picture = nullptr;
        if (CVPixelBufferPoolCreatePixelBuffer(nullptr, state_->adaptor.pixelBufferPool, &picture) != kCVReturnSuccess || !picture) return false;
        CVPixelBufferLockBaseAddress(picture, 0);
        unsigned char* rows = static_cast<unsigned char*>(CVPixelBufferGetBaseAddress(picture));
        const size_t stride = CVPixelBufferGetBytesPerRow(picture);
        // OpenGL's first row is the bottom one, a film's is the top one. An odd
        // last row or column, which the film has no room for, is left out.
        for (int y = 0; y < height_; ++y) {
            std::memcpy(rows + y * stride, bgra + static_cast<size_t>(sourceHeight_ - 1 - y) * sourceWidth_ * 4, static_cast<size_t>(width_) * 4);
        }
        CVPixelBufferUnlockBaseAddress(picture, 0);
        const bool taken = [state_->adaptor appendPixelBuffer:picture withPresentationTime:CMTimeMakeWithSeconds(seconds, 600)];
        CVPixelBufferRelease(picture);
        if (!taken) return false;
        last_ = seconds;
        ++frames_;
    }
    return true;
}

bool VideoWriter::finish(std::string& error) {
    if (!state_) return true;
    bool complete = false;
    @autoreleasepool {
        AVAssetWriter* writer = state_->writer;
        [state_->input markAsFinished];
        // Finishing happens in the background; wait for it, but not for ever.
        dispatch_semaphore_t done = dispatch_semaphore_create(0);
        [writer finishWritingWithCompletionHandler:^{
          dispatch_semaphore_signal(done);
        }];
        dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, 15 * NSEC_PER_SEC));
        complete = writer.status == AVAssetWriterStatusCompleted;
        if (!complete) error = writer.error ? writer.error.localizedDescription.UTF8String : "the film could not be finished";
    }
    delete state_;
    state_ = nullptr;
    return complete;
}
