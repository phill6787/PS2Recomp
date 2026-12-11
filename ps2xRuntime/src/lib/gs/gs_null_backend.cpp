#include "runtime/gs/gs_null_backend.h"

void GSNullBackend::Initialize(uint8_t *vram, uint32_t vramSize)
{
    m_vram = vram;
    m_vramSize = vramSize;
}

void GSNullBackend::Reset()
{
}

void GSNullBackend::Submit(const GSPrimitiveBatch &)
{
}

void GSNullBackend::LoadClut(const GSTex0Reg &, const GSTexClutReg &)
{
}

void GSNullBackend::BeginTransfer(const GSTransferCommand &)
{
}

void GSNullBackend::UploadImage(const uint8_t *, uint32_t)
{
}

void GSNullBackend::Flush()
{
}

void GSNullBackend::TextureFlush()
{
}

void GSNullBackend::Sync(GSSyncReason)
{
}

PresentationFrame GSNullBackend::Present(const GSPresentationRequest &)
{
    return PresentationFrame{};
}

bool GSNullBackend::ClearFramebuffer(const GSContext &, uint32_t)
{
    return true;
}

uint32_t GSNullBackend::ConsumeLocalToHostBytes(uint8_t *, uint32_t)
{
    return 0;
}

uint32_t GSNullBackend::ReadVram(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t) const
{
    return 0;
}

void GSNullBackend::WriteVram(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t)
{
}

void GSNullBackend::SnapshotVram(std::vector<uint8_t> &out) const
{
    out.assign(m_vramSize, 0);
}

GSTransferSnapshot GSNullBackend::GetTransferSnapshot() const
{
    GSTransferSnapshot snapshot;
    return snapshot;
}
