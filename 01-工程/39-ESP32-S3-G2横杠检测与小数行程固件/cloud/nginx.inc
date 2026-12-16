    location = /trail-car {
        return 302 /trail-car/;
    }
    location = /trail-car/device {
        # The board polls over one TLS session. Avoid re-handshaking every 100 requests.
        keepalive_requests 10000;
        client_max_body_size 20k;
        proxy_http_version 1.1;
        proxy_set_header Connection "";
        proxy_pass http://127.0.0.1:18765/device;
        proxy_read_timeout 5s;
    }
    location ^~ /trail-car/ {
        keepalive_requests 2000;
        auth_basic off;
        client_max_body_size 4k;
        proxy_http_version 1.1;
        proxy_set_header Connection "";
        proxy_set_header Authorization "";
        proxy_pass http://127.0.0.1:18765/;
        proxy_read_timeout 5s;
    }
