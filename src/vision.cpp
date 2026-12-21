#include "drive/processing.hpp"
#include "drive/camera.hpp"

#include <array>
#include <cmath>
#ifdef DRIVE_VISION
#include <onnxruntime_cxx_api.h>
#endif

namespace drive
{
class VisionDetector::Impl
{
  public:
#ifdef DRIVE_VISION
    Impl(const std::string& file, unsigned threads, float threshold)
        : threshold_(threshold), env_(ORT_LOGGING_LEVEL_ERROR, "driveipc-vision"),
          session_(env_, file.c_str(), options(threads)), input_(3 * SIDE * SIDE)
    {
        Ort::AllocatorWithDefaultOptions allocator;
        if (session_.GetInputCount() != 1 || session_.GetOutputCount() != outputs_.size()
            || session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape() != std::vector<int64_t>{1,3,SIDE,SIDE})
            throw std::runtime_error("expected the DriveIPC NanoDet 416 model");
        inputName_ = session_.GetInputNameAllocated(0, allocator).get();
        // Determine which tensor contains classes and which contains box bins at each stride.
        for (size_t i = 0; i < outputs_.size(); ++i)
        {
            const auto shape = session_.GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
            if (shape.size() != 3 || shape[0] != 1 || (shape[2] != 80 && shape[2] != 32))
                throw std::runtime_error("unexpected NanoDet output dimensions");
            const int64_t n = shape[1];
            if (n != 2704 && n != 676 && n != 169)
                throw std::runtime_error("unexpected NanoDet feature map size");
            const auto level = n == 2704 ? 0 : (n == 676 ? 1 : 2);
            outputs_[2*level + (shape[2] == 32)] = session_.GetOutputNameAllocated(i,allocator).get();
        }
        if (std::any_of(outputs_.begin(), outputs_.end(), [](const std::string& name) { return name.empty(); }))
            throw std::runtime_error("incomplete NanoDet output tensors");
    }

    std::vector<Detection> detect(const Image& image)
    {
        const double scale = double(SIDE) / std::max(image.width,image.height);
        const int width = std::max(1, int(std::lround(image.width*scale)));
        const int height = std::max(1, int(std::lround(image.height*scale)));
        const int left = (SIDE-width)/2;
        const int top = (SIDE-height)/2;
        // The released network expects normalized BGR in planar NCHW order.
        constexpr float mean[]{103.53f,116.28f,123.675f};
        constexpr float stddev[]{57.375f,57.12f,58.395f};
        for (int channel = 0; channel < 3; ++channel)
        {
            auto* plane = input_.data() + channel*SIDE*SIDE;
            std::fill(plane, plane+SIDE*SIDE, -mean[channel]/stddev[channel]);
            for (int y = 0; y < height; ++y)
            {
                const auto sy = std::clamp((y+0.5)*image.height/height-0.5, 0.0, double(image.height-1));
                const auto iy = static_cast<unsigned>(sy);
                const auto fy = static_cast<float>(sy-iy);
                const auto next = std::min(iy+1, image.height-1);
                for (int x = 0; x < width; ++x)
                {
                    const auto sx = std::clamp((x+0.5)*image.width/width-0.5, 0.0, double(image.width-1));
                    const auto ix = static_cast<unsigned>(sx);
                    const auto jx = std::min(ix+1, image.width-1);
                    const auto fx = static_cast<float>(sx-ix);
                    const auto a = image.pixels[(iy*image.width+ix)*3+2-channel]*(1-fx)
                                 + image.pixels[(iy*image.width+jx)*3+2-channel]*fx;
                    const auto b = image.pixels[(next*image.width+ix)*3+2-channel]*(1-fx)
                                 + image.pixels[(next*image.width+jx)*3+2-channel]*fx;
                    plane[(top+y)*SIDE+left+x] = (a*(1-fy)+b*fy-mean[channel])/stddev[channel];
                }
            }
        }
        auto cpu = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        constexpr std::array<int64_t,4> shape{1,3,SIDE,SIDE};
        auto tensor = Ort::Value::CreateTensor<float>(cpu,input_.data(),input_.size(),shape.data(),shape.size());
        const char* input = inputName_.c_str();
        std::array<const char*,6> names{};
        for (size_t i = 0; i < outputs_.size(); ++i) names[i] = outputs_[i].c_str();
        const auto output = session_.Run(Ort::RunOptions{nullptr},&input,&tensor,1,names.data(),names.size());
        std::vector<Detection> candidates;
        for (int level = 0; level < 3; ++level)
        {
            const int stride = 8 << level;
            const int side = SIDE/stride;
            const auto* scores = output[2*level].GetTensorData<float>();
            const auto* bins = output[2*level+1].GetTensorData<float>();
            for (int i = 0; i < side*side; ++i)
            {
                const auto* row = scores+i*80;
                const auto best = std::max_element(row,row+80);
                const auto label = static_cast<int>(best-row);
                if (!std::isfinite(*best) || *best < threshold_ || (label > 3 && label != 5 && label != 7 && !roadside(label))) continue;
                const float x = (i%side)*stride + (stride-1)*0.5f;
                const float y = (i/side)*stride + (stride-1)*0.5f;
                const auto* box = bins+i*32;
                const auto toX = [&](float p) { return std::clamp((p-left)*image.width/width, 0.0f, float(image.width)); };
                const auto toY = [&](float p) { return std::clamp((p-top)*image.height/height, 0.0f, float(image.height)); };
                Detection d{toX(x-distance(box)*stride),toY(y-distance(box+8)*stride),
                            toX(x+distance(box+16)*stride),toY(y+distance(box+24)*stride),*best,label};
                if (d.right-d.left >= 4 && d.bottom-d.top >= 4) candidates.push_back(d);
            }
        }
        std::stable_sort(candidates.begin(),candidates.end(),[](const Detection& a,const Detection& b) { return a.score > b.score; });
        std::vector<Detection> kept;
        for (const auto& candidate : candidates)
        {
            if (kept.size() == MAX_BOXES) break;
            if (std::none_of(kept.begin(),kept.end(),[&](const Detection& other) {
                    return roadside(candidate.label)==roadside(other.label)
                        && intersectionOverUnion(candidate,other) > 0.55f;
                })) kept.push_back(candidate);
        }
        return kept;
    }

  private:
    static constexpr int SIDE = 416;
    static Ort::SessionOptions options(unsigned threads)
    {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(threads);
        options.SetInterOpNumThreads(1);
        options.AddConfigEntry("session.intra_op.allow_spinning", "0");
        return options;
    }
    static float distance(const float* bins)
    {
        const float largest = *std::max_element(bins,bins+8);
        float sum = 0, weight = 0;
        for (int i = 0; i < 8; ++i)
        {
            const float ex = std::exp(bins[i]-largest);
            sum += ex;
            weight += i*ex;
        }
        return weight/sum;
    }
    float threshold_;
    Ort::Env env_;
    Ort::Session session_;
    std::vector<float> input_;
    std::string inputName_;
    std::array<std::string,6> outputs_;
#endif
};

VisionDetector::VisionDetector(const std::string& model, unsigned threads, float threshold)
{
    if (model == "off") return;
#ifdef DRIVE_VISION
    if (model.empty()) throw std::runtime_error("vision requires --model FILE (or explicit --model off)");
    model_ = std::make_unique<Impl>(model,threads,threshold);
#else
    static_cast<void>(threads);
    static_cast<void>(threshold);
    throw std::runtime_error("built without NanoDet; use DRIVE_VISION=ON or --model off");
#endif
}

VisionDetector::~VisionDetector() = default;

Processed VisionDetector::process(const Header& h)
{
    const auto image = decodeCamera(h,true);
    Processed result;
    std::vector<Detection> detections;
#ifdef DRIVE_VISION
    if (model_)
    {
        result.inferenceStartNs = ns();
        detections = model_->detect(image);
        result.inferenceNs = ns()-result.inferenceStartNs;
    }
#endif
    result.summary = {detections.size(),detections.empty() ? 0 : detections.front().score,double(image.width),double(image.height)};
    result.format = VISION_FORMAT;
    const double scale = std::min(1.,600./std::max(image.width,image.height));
    VisionMeta meta{image.width,image.height,std::max(1U,unsigned(std::round(scale*image.width))),
                    std::max(1U,unsigned(std::round(scale*image.height))),
                    static_cast<uint32_t>(detections.size()),model_ ? 1U : 0U};
    auto preview = jpegPreview(image,meta.previewWidth,meta.previewHeight);
    while (preview.size()>120*1024)
    {
        meta.previewWidth=std::max(1U,meta.previewWidth/2);
        meta.previewHeight=std::max(1U,meta.previewHeight/2);
        preview=jpegPreview(image,meta.previewWidth,meta.previewHeight);
    }
    result.detail.reserve(sizeof(meta)+detections.size()*sizeof(Detection)+preview.size());
    appendBytes(result.detail,&meta,sizeof(meta));
    appendBytes(result.detail,detections.data(),detections.size()*sizeof(Detection));
    appendBytes(result.detail,preview.data(),preview.size());
    return result;
}
} // namespace drive
