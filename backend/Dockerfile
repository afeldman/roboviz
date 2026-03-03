# Build backend
FROM golang:1.21-alpine AS builder

WORKDIR /build

# Install dependencies
RUN apk add --no-cache git make

COPY go.mod go.sum ./
RUN go mod download

COPY . .

# Build binary
RUN go build -o roboviz \
    -ldflags="-s -w" \
    ./cmd/roboviz

# Runtime image
FROM alpine:latest

WORKDIR /app

RUN apk add --no-cache ca-certificates tzdata

COPY --from=builder /build/roboviz /app/

# Frontend static files (will be mounted via docker-compose)
RUN mkdir -p /app/frontend/dist /app/models

EXPOSE 3000

ENTRYPOINT ["/app/roboviz"]
CMD ["serve"]
